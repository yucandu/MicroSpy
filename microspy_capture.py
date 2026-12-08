#!/usr/bin/env python3
"""
microspy_capture.py - PC side of microspy "PC Mode".

  1. Opens the USB-CDC port, waits for Enter, tells the device to start ('S').
  2. Does nothing but read bytes until Enter is pressed again, then sends 'X'.
  3. Decodes the raw INA228 VSHUNT stream and opens a fast pyqtgraph viewer:
       mouse wheel        zoom time axis (Ctrl+wheel zooms current axis)
       left-drag          highlight a time window  (toolbar "Select" mode)
                          or pan                   (toolbar "Pan" mode)
       middle-drag        pan (always)
       right-drag         scale axes
       hover              live time / current / power / running charge readout
       highlighted window charge, energy, average current and power

Requirements:  pip install pyserial numpy pyqtgraph PyQt6

Usage:
    python microspy_capture.py                  # auto-detect the ESP32 port
    python microspy_capture.py --port COM7
    python microspy_capture.py --save cap.bin   # also keep the raw bytes
    python microspy_capture.py --load cap.bin   # view a saved capture
    python microspy_capture.py --shunt 0.016    # override the shunt (ohms)
"""

import argparse
import datetime
import struct
import sys
import threading
import time

import numpy as np
import serial
import serial.tools.list_ports

import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

# ─────────────────────────────────────────────────────────────
# Wire protocol (must match microspy.cpp)
# ─────────────────────────────────────────────────────────────
MAGIC = 0xA5
FRAME_INFO = 0x01
FRAME_DATA = 0x02
FRAME_END = 0x03

INFO_LEN = 22          # magic, type, version, adcrange, ct, pkt_samples, 4 x float32
DATA_HDR_LEN = 14      # magic, type, count u16, seq u16, first_idx u32, t_us u32
END_LEN = 22           # magic, type, 5 x u32
MAX_PKT_SAMPLES = 255  # sanity limit while resynchronising
INA_FAILED = 0xFFFFFFFF

# INA228 VSHUNT LSB (20-bit value in register bits 23:4)
VSHUNT_LSB_V = {0: 312.5e-9, 1: 78.125e-9}
ESP_VID = 0x303A       # Espressif USB vendor id


class CaptureError(Exception):
    pass


# ─────────────────────────────────────────────────────────────
# Serial capture - nothing else runs while this loop is going
# ─────────────────────────────────────────────────────────────
def find_port():
    ports = list(serial.tools.list_ports.comports())
    espressif = [p for p in ports if p.vid == ESP_VID]
    if len(espressif) == 1:
        return espressif[0].device
    if len(ports) == 1:
        return ports[0].device

    print("Could not pick a port automatically. Use --port. Available ports:")
    for p in ports:
        print(f"  {p.device}  {p.description}")
    sys.exit(1)


def wait_for_enter(stop_event):
    input()
    stop_event.set()


def end_frame_at_tail(tail):
    if len(tail) < END_LEN:
        return False
    return tail[-END_LEN] == MAGIC and tail[-END_LEN + 1] == FRAME_END


def capture(port):
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 2000000      # ignored by USB-CDC
    ser.timeout = 0.05
    ser.dtr = True
    ser.open()
    try:
        ser.set_buffer_size(rx_size=8 * 1024 * 1024)   # Windows only
    except (AttributeError, OSError, ValueError):
        pass

    input("Select PC MODE on the device and press SELECT, then press Enter to begin... ")
    ser.reset_input_buffer()
    ser.write(b"S")
    ser.flush()

    print("capturing, press enter to stop")
    stop_event = threading.Event()
    threading.Thread(target=wait_for_enter, args=(stop_event,), daemon=True).start()

    chunks = []
    while not stop_event.is_set():
        waiting = ser.in_waiting
        if waiting > 0:
            data = ser.read(waiting)
        else:
            data = ser.read(1)      # blocks up to the 50 ms timeout
        if data:
            chunks.append(data)

    # Ask the device to stop, then collect everything up to its END frame
    ser.write(b"X")
    ser.flush()
    tail = b""
    deadline = time.time() + 2.0
    while time.time() < deadline:
        waiting = ser.in_waiting
        data = ser.read(waiting if waiting > 0 else 1)
        if data:
            chunks.append(data)
            tail = (tail + data)[-64:]
            if end_frame_at_tail(tail):
                break
    ser.close()
    return b"".join(chunks)


# ─────────────────────────────────────────────────────────────
# Stream parsing and decoding
# ─────────────────────────────────────────────────────────────
class ParsedStream:
    def __init__(self):
        self.info = None
        self.end = None
        self.headers = []       # (seq, first_idx, t_us, count) per DATA frame
        self.payloads = []      # raw sample bytes per DATA frame
        self.skipped_bytes = 0


def parse_stream(buf):
    parsed = ParsedStream()
    view = memoryview(buf)
    n = len(buf)
    i = 0

    while i < n:
        j = buf.find(b"\xa5", i)
        if j < 0:
            parsed.skipped_bytes += n - i
            break
        parsed.skipped_bytes += j - i
        i = j
        if i + 2 > n:
            break

        frame_type = buf[i + 1]

        if frame_type == FRAME_DATA and i + DATA_HDR_LEN <= n:
            count, seq, first_idx, t_us = struct.unpack_from("<HHII", buf, i + 2)
            frame_len = DATA_HDR_LEN + 3 * count
            frame_ok = 0 < count <= MAX_PKT_SAMPLES and i + frame_len <= n
            if frame_ok and i + frame_len < n:
                frame_ok = buf[i + frame_len] == MAGIC     # next frame must start here
            if frame_ok:
                parsed.headers.append((seq, first_idx, t_us, count))
                parsed.payloads.append(view[i + DATA_HDR_LEN:i + frame_len])
                i += frame_len
                continue

        elif frame_type == FRAME_INFO and i + INFO_LEN <= n:
            fields = struct.unpack_from("<BBBBffff", buf, i + 2)
            if fields[0] == 1 and parsed.info is None:
                parsed.info = {
                    "adcrange": fields[1],
                    "ct_code": fields[2],
                    "pkt_samples": fields[3],
                    "vbus_v": fields[4],
                    "shunt_ohms": fields[5],
                    "nominal_ts_us": fields[6],
                    "zero_offset_a": fields[7],
                }
                i += INFO_LEN
                continue

        elif frame_type == FRAME_END and i + END_LEN <= n:
            fields = struct.unpack_from("<IIIII", buf, i + 2)
            parsed.end = {
                "total_edges": fields[0],
                "missed": fields[1],
                "pkts_dropped": fields[2],
                "alert_timeouts": fields[3],
                "i2c_errors": fields[4],
            }
            i += END_LEN
            continue

        # Not a valid frame here: skip this byte and look for the next 0xA5
        parsed.skipped_bytes += 1
        i += 1

    return parsed


class Capture:
    """Decoded capture: one float32 current value per conversion, NaN where a
    conversion was lost, plus a running-charge array for fast integration."""

    pass


def decode_capture(buf, shunt_override=None, apply_zero=True):
    parsed = parse_stream(buf)

    if parsed.info is None:
        if parsed.end is not None and parsed.end["i2c_errors"] == INA_FAILED:
            raise CaptureError("The device could not talk to the INA228 in PC Mode.")
        raise CaptureError("No data received. Is the device showing 'PC Mode', "
                           "and is this the right port?")
    if len(parsed.headers) == 0:
        raise CaptureError("The device sent a header but no samples.")

    info = parsed.info
    headers = np.array(parsed.headers, dtype=np.int64)
    seq = headers[:, 0]
    first_idx = headers[:, 1]
    t_us = headers[:, 2]
    counts = headers[:, 3]
    total = int(counts.sum())

    # ── raw 24-bit signed -> 20-bit signed VSHUNT counts ──
    raw_bytes = np.frombuffer(b"".join(parsed.payloads), dtype=np.uint8)
    raw_bytes = raw_bytes.reshape(-1, 3).astype(np.int32)
    value = (raw_bytes[:, 0] << 16) | (raw_bytes[:, 1] << 8) | raw_bytes[:, 2]
    value = np.where(value & 0x800000, value - 0x1000000, value)
    value = value >> 4

    # ── conversion number of every sample ──
    frame_start = np.cumsum(counts) - counts
    frame_of_sample = np.repeat(np.arange(len(counts)), counts)
    position_in_frame = np.arange(total) - frame_start[frame_of_sample]
    idx = first_idx[frame_of_sample] + position_in_frame

    if np.any(np.diff(idx) <= 0):
        order = np.argsort(idx, kind="stable")
        idx = idx[order]
        value = value[order]
        keep = np.concatenate(([True], np.diff(idx) > 0))
        idx = idx[keep]
        value = value[keep]

    idx0 = int(idx[0])
    span = int(idx[-1]) - idx0 + 1

    # ── real sample period from the ESP32 timestamps ──
    # t_us is a wrapping 32-bit counter, so unwrap it from the frame-to-frame deltas
    deltas = np.diff(t_us) % (1 << 32)
    frame_t_unwrapped = t_us[0] + np.concatenate(([0], np.cumsum(deltas)))
    nominal_ts_us = float(info["nominal_ts_us"])
    ts_us = nominal_ts_us
    ts_source = "nominal"
    if len(frame_t_unwrapped) >= 2 and frame_t_unwrapped[-1] > frame_t_unwrapped[0]:
        # Each frame timestamp marks its first sample, so compare frame-start indices.
        sample_intervals = max(1, int(first_idx[-1]) - int(first_idx[0]))
        ts_us = float(frame_t_unwrapped[-1] - frame_t_unwrapped[0]) / sample_intervals
        ts_source = "measured"
    ts_s = ts_us * 1e-6

    # ── convert to amps ──
    shunt = info["shunt_ohms"] if shunt_override is None else shunt_override
    if not np.isfinite(shunt) or shunt <= 0:
        raise CaptureError("Shunt value is invalid, pass --shunt <ohms>.")
    lsb_v = VSHUNT_LSB_V[info["adcrange"]]
    amps = value.astype(np.float64) * lsb_v / shunt
    if apply_zero:
        amps -= info["zero_offset_a"]

    # ── place samples on a uniform grid, NaN where conversions were lost ──
    y64 = np.full(span, np.nan, dtype=np.float64)
    y64[idx - idx0] = amps
    gap_mask = np.isnan(y64)
    n_gaps = int(gap_mask.sum())

    # Gaps are bridged linearly for integration only
    filled = y64
    if n_gaps > 0:
        filled = y64.copy()
        good = np.flatnonzero(~gap_mask)
        bad = np.flatnonzero(gap_mask)
        filled[bad] = np.interp(bad, good, y64[good])

    cap = Capture()
    cap.y = y64.astype(np.float32)
    cap.q_cum = np.concatenate(([0.0], np.cumsum(filled) * ts_s))   # coulombs, length n+1
    cap.n = span  # Duration uses span * ts_s, including one interval after the last sample.
    cap.ts_s = ts_s
    cap.ts_source = ts_source
    cap.nominal_ts_us = nominal_ts_us
    cap.vbus_v = float(info["vbus_v"])
    cap.shunt_ohms = float(shunt)
    cap.adcrange = int(info["adcrange"])
    cap.zero_offset_a = float(info["zero_offset_a"]) if apply_zero else 0.0
    cap.has_gaps = n_gaps > 0
    cap.n_gap_samples = n_gaps
    cap.end = parsed.end
    cap.skipped_bytes = parsed.skipped_bytes
    cap.frames = len(parsed.headers)
    cap.seq_breaks = int(np.sum((np.diff(seq) % 65536) != 1))
    return cap


# ─────────────────────────────────────────────────────────────
# Formatting helpers
# ─────────────────────────────────────────────────────────────
def fmt_current(amps):
    magnitude = abs(amps)
    if magnitude < 1e-6:
        return f"{amps * 1e9:.1f} nA"
    if magnitude < 1e-3:
        return f"{amps * 1e6:.2f} uA"
    if magnitude < 1.0:
        return f"{amps * 1e3:.3f} mA"
    return f"{amps:.4f} A"


def fmt_charge(coulombs):
    mah = coulombs / 3.6
    magnitude = abs(mah)
    if magnitude < 0.999:
        return f"{mah * 1e3:.2f} uAh"
    if magnitude < 999.9:
        return f"{mah:.3f} mAh"
    return f"{mah / 1e3:.4f} Ah"


def fmt_energy(joules):
    mwh = joules / 3.6
    magnitude = abs(mwh)
    if magnitude < 0.999:
        return f"{mwh * 1e3:.2f} uWh"
    if magnitude < 999.9:
        return f"{mwh:.3f} mWh"
    return f"{mwh / 1e3:.4f} Wh"


def fmt_power(watts):
    magnitude = abs(watts)
    if magnitude < 1e-3:
        return f"{watts * 1e6:.2f} uW"
    if magnitude < 1.0:
        return f"{watts * 1e3:.3f} mW"
    return f"{watts:.4f} W"


def fmt_time(seconds):
    if seconds < 1e-3:
        return f"{seconds * 1e6:.0f} us"
    if seconds < 1.0:
        return f"{seconds * 1e3:.2f} ms"
    return f"{seconds:.4f} s"


def print_summary(cap):
    duration = cap.n * cap.ts_s
    print()
    print(f"Samples        : {cap.n - cap.n_gap_samples} of {cap.n} conversions"
          f"  ({cap.frames} frames)")
    print(f"Duration       : {duration:.3f} s")
    print(f"Sample period  : {cap.ts_s * 1e6:.2f} us ({cap.ts_source}),"
          f" {1.0 / cap.ts_s:.0f} Sa/s")
    print(f"Bus voltage    : {cap.vbus_v:.4f} V (single measurement at start)")
    print(f"Shunt          : {cap.shunt_ohms:g} ohm, ADCRANGE={cap.adcrange}")
    print(f"Zero offset    : {cap.zero_offset_a * 1e6:.3f} uA subtracted")
    if cap.end is not None:
        print(f"Device report  : {cap.end['total_edges']} conversions, "
              f"{cap.end['missed']} missed, {cap.end['pkts_dropped']} frames dropped, "
              f"{cap.end['i2c_errors']} I2C errors")
    else:
        print("WARNING: END frame not received, totals above are from the PC side only.")
    if cap.n_gap_samples > 0:
        print(f"WARNING: {cap.n_gap_samples} conversions are missing (shown as gaps).")
    if cap.skipped_bytes > 0 or cap.seq_breaks > 0:
        print(f"WARNING: {cap.skipped_bytes} unparsed bytes, "
              f"{cap.seq_breaks} frame sequence breaks.")
    print()


# ─────────────────────────────────────────────────────────────
# Min/max pyramid: the plot only ever draws about 2 points per pixel
# ─────────────────────────────────────────────────────────────
class PeakPyramid:
    def __init__(self, y, factor=4, smallest=4096):
        self.y = y
        self.factor = factor
        self.level_min = [y]        # level 0 is the raw data
        self.level_max = [y]
        mn = y
        mx = y
        while len(mn) > smallest:
            mn, mx = self._reduce(mn, mx, factor)
            self.level_min.append(mn)
            self.level_max.append(mx)

    @staticmethod
    def _reduce(mn, mx, factor):
        full = (len(mn) // factor) * factor
        new_mn = mn[:full].reshape(-1, factor).min(axis=1)
        new_mx = mx[:full].reshape(-1, factor).max(axis=1)
        if full < len(mn):
            new_mn = np.append(new_mn, mn[full:].min())
            new_mx = np.append(new_mx, mx[full:].max())
        return new_mn, new_mx

    def query(self, i0, i1, width_px):
        """Return (x in sample-index units, y) to draw for samples [i0, i1)."""
        n = len(self.y)
        i0 = max(0, i0)
        i1 = min(n, i1)
        if i1 <= i0:
            return np.zeros(0), np.zeros(0, dtype=np.float32)

        visible = i1 - i0
        if visible <= 2 * width_px:
            return np.arange(i0, i1, dtype=np.float64), self.y[i0:i1]

        # Coarsest level that still gives at least one bucket per pixel
        level = 0
        step = 1
        while level + 1 < len(self.level_min) and visible / (step * self.factor) >= width_px:
            level += 1
            step *= self.factor

        b0 = i0 // step
        b1 = min(len(self.level_min[level]), -(-i1 // step))
        mins = self.level_min[level][b0:b1]
        maxs = self.level_max[level][b0:b1]

        centres = (np.arange(b0, b1, dtype=np.float64) + 0.5) * step
        x = np.repeat(centres, 2)
        y = np.empty(2 * len(mins), dtype=np.float32)
        y[0::2] = mins
        y[1::2] = maxs
        return x, y


# ─────────────────────────────────────────────────────────────
# Viewer
# ─────────────────────────────────────────────────────────────
class ScopeViewBox(pg.ViewBox):
    """Wheel zooms time (Ctrl+wheel zooms current). In select mode a left-drag
    emits a time window instead of panning."""

    sigSelectDrag = QtCore.Signal(float, float, bool)

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.select_mode = True
        self.setMenuEnabled(False)

    def wheelEvent(self, ev, axis=None):
        if ev.modifiers() & QtCore.Qt.KeyboardModifier.ControlModifier:
            super().wheelEvent(ev, axis=1)
        else:
            super().wheelEvent(ev, axis=0)

    def mouseDragEvent(self, ev, axis=None):
        left = ev.button() == QtCore.Qt.MouseButton.LeftButton
        if self.select_mode and left:
            ev.accept()
            start_x = self.mapToView(ev.buttonDownPos()).x()
            now_x = self.mapToView(ev.pos()).x()
            self.sigSelectDrag.emit(start_x, now_x, ev.isFinish())
        else:
            super().mouseDragEvent(ev, axis)


class ScopeWindow(QtWidgets.QMainWindow):
    def __init__(self, cap):
        super().__init__()
        self.cap = cap
        self.pyramid = PeakPyramid(cap.y)
        self.t_end = cap.n * cap.ts_s
        self.connect_mode = "finite" if cap.has_gaps else "all"

        self.setWindowTitle(f"microspy capture - {self.t_end:.3f} s, "
                            f"{1.0 / cap.ts_s:.0f} Sa/s")
        self.resize(1400, 800)

        # ── plot ──
        self.view_box = ScopeViewBox()
        self.plot = pg.PlotWidget(viewBox=self.view_box)
        self.plot.setLabel("left", "Current", units="A")
        self.plot.setLabel("bottom", "Time", units="s")
        self.plot.showGrid(x=True, y=True, alpha=0.25)
        self.plot.setClipToView(False)

        self.curve = pg.PlotCurveItem(pen=pg.mkPen((80, 200, 255), width=1),
                                      connect=self.connect_mode)
        self.plot.addItem(self.curve)

        self.hover_line = pg.InfiniteLine(angle=90, movable=False,
                                          pen=pg.mkPen((255, 255, 255, 90), width=1))
        self.hover_dot = pg.ScatterPlotItem(size=8, pen=None, brush=pg.mkBrush(255, 220, 0))
        self.plot.addItem(self.hover_line, ignoreBounds=True)
        self.plot.addItem(self.hover_dot, ignoreBounds=True)
        self.hover_line.hide()

        self.region = pg.LinearRegionItem(values=(0.0, 0.0), movable=True,
                                          brush=pg.mkBrush(255, 200, 0, 45))
        self.region.setZValue(10)
        self.region.setBounds((0.0, self.t_end))
        self.region.hide()
        self.plot.addItem(self.region, ignoreBounds=True)

        self.view_box.setLimits(xMin=0.0, xMax=self.t_end, minXRange=cap.ts_s * 10)
        self.view_box.setAutoVisible(y=True)
        self.view_box.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)

        # ── readout labels ──
        label_style = "font-family: Consolas, 'DejaVu Sans Mono', monospace; font-size: 13px; padding: 4px;"
        self.hover_label = QtWidgets.QLabel("Hover over the trace")
        self.hover_label.setStyleSheet(label_style)
        self.select_label = QtWidgets.QLabel("Drag on the plot to highlight a time window")
        self.select_label.setStyleSheet(label_style + " color: #ffd24a;")

        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.addWidget(self.hover_label)
        layout.addWidget(self.plot, stretch=1)
        layout.addWidget(self.select_label)
        self.setCentralWidget(central)

        self.build_toolbar()
        self.statusBar().showMessage(
            "Wheel: zoom time   Ctrl+wheel: zoom current   Middle-drag: pan   "
            "Left-drag: select (Select mode) or pan (Pan mode)")

        # ── signals ──
        self.view_box.sigXRangeChanged.connect(self.on_x_range_changed)
        self.view_box.sigResized.connect(self.on_x_range_changed)
        self.view_box.sigSelectDrag.connect(self.on_select_drag)
        self.region.sigRegionChanged.connect(self.update_selection_quick)
        self.region.sigRegionChangeFinished.connect(self.update_selection_full)
        self.mouse_proxy = pg.SignalProxy(self.plot.scene().sigMouseMoved,
                                          rateLimit=60, slot=self.on_mouse_moved)

        self.view_box.setXRange(0.0, self.t_end, padding=0.0)
        self.refresh_curve()

    # ── toolbar ──
    def build_toolbar(self):
        action_class = getattr(QtGui, "QAction", None) or QtWidgets.QAction
        toolbar = self.addToolBar("Tools")
        toolbar.setMovable(False)

        group_class = getattr(QtGui, "QActionGroup", None) or QtWidgets.QActionGroup
        mode_group = group_class(self)
        mode_group.setExclusive(True)

        self.select_action = action_class("Select", self)
        self.select_action.setCheckable(True)
        self.select_action.setChecked(True)
        self.select_action.setToolTip("Left-drag highlights a time window")
        self.select_action.triggered.connect(lambda: self.set_select_mode(True))
        mode_group.addAction(self.select_action)
        toolbar.addAction(self.select_action)

        self.pan_action = action_class("Pan", self)
        self.pan_action.setCheckable(True)
        self.pan_action.setToolTip("Left-drag pans")
        self.pan_action.triggered.connect(lambda: self.set_select_mode(False))
        mode_group.addAction(self.pan_action)
        toolbar.addAction(self.pan_action)

        toolbar.addSeparator()

        zoom_sel = action_class("Zoom to selection", self)
        zoom_sel.triggered.connect(self.zoom_to_selection)
        toolbar.addAction(zoom_sel)

        zoom_all = action_class("Show all", self)
        zoom_all.triggered.connect(self.show_all)
        toolbar.addAction(zoom_all)

        clear_sel = action_class("Clear selection", self)
        clear_sel.triggered.connect(self.clear_selection)
        toolbar.addAction(clear_sel)

        toolbar.addSeparator()

        auto_y = action_class("Auto Y", self)
        auto_y.setCheckable(True)
        auto_y.setChecked(True)
        auto_y.setToolTip("Fit the current axis to the visible data")
        auto_y.toggled.connect(self.set_auto_y)
        toolbar.addAction(auto_y)

    def set_select_mode(self, enabled):
        self.view_box.select_mode = enabled

    def set_auto_y(self, enabled):
        self.view_box.enableAutoRange(axis=pg.ViewBox.YAxis, enable=enabled)

    def show_all(self):
        self.view_box.setXRange(0.0, self.t_end, padding=0.0)
        self.view_box.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)

    def zoom_to_selection(self):
        if not self.region.isVisible():
            return
        t0, t1 = self.region.getRegion()
        if t1 > t0:
            self.view_box.setXRange(t0, t1, padding=0.02)

    def clear_selection(self):
        self.region.hide()
        self.select_label.setText("Drag on the plot to highlight a time window")

    # ── curve refresh ──
    def on_x_range_changed(self, *args):
        self.refresh_curve()

    def refresh_curve(self):
        x_min, x_max = self.view_box.viewRange()[0]
        ts = self.cap.ts_s
        i0 = int(np.floor(x_min / ts)) - 1
        i1 = int(np.ceil(x_max / ts)) + 2
        width_px = max(200, int(self.view_box.width()))
        x_index, y = self.pyramid.query(i0, i1, width_px)
        self.curve.setData(x_index * ts, y, connect=self.connect_mode)

    # ── hover ──
    def on_mouse_moved(self, event):
        scene_pos = event[0]
        if not self.view_box.sceneBoundingRect().contains(scene_pos):
            return
        point = self.view_box.mapSceneToView(scene_pos)
        ts = self.cap.ts_s
        i = int(round(point.x() / ts))
        i = min(max(i, 0), self.cap.n - 1)

        t = i * ts
        current = float(self.cap.y[i])
        self.hover_line.setPos(t)
        self.hover_line.show()

        if np.isnan(current):
            self.hover_dot.setData([], [])
            self.hover_label.setText(f"t = {fmt_time(t)}    (missing conversion)")
            return

        self.hover_dot.setData([t], [current])
        power = current * self.cap.vbus_v
        charge = self.cap.q_cum[i]
        energy = charge * self.cap.vbus_v
        self.hover_label.setText(
            f"t = {fmt_time(t):>11}    I = {fmt_current(current):>11}    "
            f"P = {fmt_power(power):>10}    "
            f"charge since start = {fmt_charge(charge)}    energy = {fmt_energy(energy)}")

    # ── selection ──
    def on_select_drag(self, x_start, x_now, finished):
        t0 = min(x_start, x_now)
        t1 = max(x_start, x_now)
        t0 = max(t0, 0.0)
        t1 = min(t1, self.t_end)
        self.region.setRegion((t0, t1))
        self.region.show()
        if finished:
            self.update_selection_full()

    def selection_samples(self):
        t0, t1 = self.region.getRegion()
        ts = self.cap.ts_s
        i0 = int(round(t0 / ts))
        i1 = int(round(t1 / ts))
        i0 = min(max(i0, 0), self.cap.n)
        i1 = min(max(i1, 0), self.cap.n)
        return i0, i1

    def selection_text(self, with_extremes):
        i0, i1 = self.selection_samples()
        if i1 <= i0:
            return "Selection too small"

        ts = self.cap.ts_s
        duration = (i1 - i0) * ts
        charge = self.cap.q_cum[i1] - self.cap.q_cum[i0]
        energy = charge * self.cap.vbus_v
        avg_current = charge / duration
        avg_power = energy / duration

        text = (f"SELECTION  {fmt_time(i0 * ts)} -> {fmt_time(i1 * ts)}   "
                f"duration {fmt_time(duration)}   "
                f"charge {fmt_charge(charge)}   energy {fmt_energy(energy)}   "
                f"avg {fmt_current(avg_current)} / {fmt_power(avg_power)}")

        if with_extremes:
            window = self.cap.y[i0:i1]
            if not np.all(np.isnan(window)):
                text += (f"   min {fmt_current(float(np.nanmin(window)))}"
                         f"   max {fmt_current(float(np.nanmax(window)))}")
        return text

    def update_selection_quick(self):
        self.select_label.setText(self.selection_text(with_extremes=False))

    def update_selection_full(self):
        self.select_label.setText(self.selection_text(with_extremes=True))


# ─────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────
def parse_args():
    parser = argparse.ArgumentParser(description="microspy PC Mode capture and viewer")
    parser.add_argument("--port", help="serial port (default: auto-detect)")
    parser.add_argument("--load", metavar="FILE", help="view a saved raw capture instead of capturing")
    parser.add_argument("--save", metavar="FILE", help="also save the raw capture bytes")
    parser.add_argument("--shunt", type=float, help="override the shunt resistance in ohms")
    parser.add_argument("--no-zero", action="store_true",
                        help="do not subtract the device's boot zero-load offset")
    return parser.parse_args()


def main():
    args = parse_args()

    if args.load:
        with open(args.load, "rb") as f:
            raw = f.read()
    else:
        port = args.port or find_port()
        raw = capture(port)
        if args.save:
            with open(args.save, "wb") as f:
                f.write(raw)
            print(f"Raw capture saved to {args.save}")

    print(f"Received {len(raw)} bytes, decoding...")
    try:
        cap = decode_capture(raw, shunt_override=args.shunt, apply_zero=not args.no_zero)
    except CaptureError as error:
        print(f"ERROR: {error}")
        sys.exit(1)
    except Exception:
        rescue = datetime.datetime.now().strftime("microspy_capture_%Y%m%d_%H%M%S.bin")
        with open(rescue, "wb") as f:
            f.write(raw)
        print(f"Decoding failed. Raw bytes saved to {rescue} (re-run with --load).")
        raise

    print_summary(cap)

    app = pg.mkQApp("microspy")
    window = ScopeWindow(cap)
    window.show()
    app.exec()


if __name__ == "__main__":
    main()
