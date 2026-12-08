#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include <INA228.h>
#include <Wire.h>
#include <atomic>
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"

// ─────────────────────────────────────────────────────────────
// Pins
// ─────────────────────────────────────────────────────────────
#define TFT_SCLK  3
#define TFT_MOSI  4
#define TFT_CS    2
#define TFT_DC    1
#define TFT_RST   -1
#define TFT_BL    13

#define BLEEDER_SW 44
#define THRESHOLD_VL  0.5f
#define THRESHOLD_VH  0.6f

#define I2C_SDA   9
#define I2C_SCL   8

#define INA228_ADDR   0x40
#define BTN_UP     11
#define BTN_DOWN   12
#define BTN_SELECT 5

#define LM66200_OFF    10
#define LM66200_ST    6
#define NEOPIXEL_PIN  48

// ─────────────────────────────────────────────────────────────
// Direct NeoPixel driver (no RMT, no libraries, no FreeRTOS
// semaphores — pure register bit-bang inside a critical section)
// ─────────────────────────────────────────────────────────────
static portMUX_TYPE neopixel_mux = portMUX_INITIALIZER_UNLOCKED;

// ─────────────────────────────────────────────────────────────
// Forward declarations
// ─────────────────────────────────────────────────────────────
static void neopixel_set(uint8_t r, uint8_t g, uint8_t b);
static void init_fb();
static void render_frame();
static void render_alarm();
static void render_pc_mode();
static void handle_buttons();
static void fmt_current(char *buf, size_t len, float ma);
static void fmt_charge(char *buf, size_t len, float mah);
static void fmt_energy(char *buf, size_t len, float mwh);
static void fmt_power(char *buf, size_t len, float mw);
static void fmt_time(char *buf, size_t len, int sec);
static void ina228_task(void *);
static void display_task(void *);

static void neopixel_set(uint8_t r, uint8_t g, uint8_t b) {
  uint32_t grb = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;
  uint32_t mask = (1UL << (NEOPIXEL_PIN - 32));
  volatile uint32_t *set_reg = &GPIO.out1_w1ts.val;
  volatile uint32_t *clr_reg = &GPIO.out1_w1tc.val;

  taskENTER_CRITICAL(&neopixel_mux);

  for (int i = 23; i >= 0; i--) {
    if (grb & (1UL << i)) {
      *set_reg = mask;
      __asm__ __volatile__(
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
      );
      *clr_reg = mask;
      __asm__ __volatile__(
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
      );
    } else {
      *set_reg = mask;
      __asm__ __volatile__(
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
      );
      *clr_reg = mask;
      __asm__ __volatile__(
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
        "nop; nop; nop; nop; nop; nop; nop; nop;"
      );
    }
  }

  taskEXIT_CRITICAL(&neopixel_mux);
}

// ─────────────────────────────────────────────────────────────
// Display
// ─────────────────────────────────────────────────────────────
class LGFX : public lgfx::LGFX_Device
{
  lgfx::Panel_ST7789P3 _panel_instance;
  lgfx::Bus_SPI _bus_instance;
  lgfx::Light_PWM _light_instance;

public:
  LGFX(void)
  {
    {
      auto cfg = _bus_instance.config();
      cfg.spi_host = SPI3_HOST;
      cfg.spi_mode = 0;
      cfg.freq_write = 40000000;
      cfg.freq_read = 20000000;
      cfg.spi_3wire = true;
      cfg.use_lock = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk = TFT_SCLK;
      cfg.pin_mosi = TFT_MOSI;
      cfg.pin_miso = -1;
      cfg.pin_dc   = TFT_DC;
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }
    {
      auto cfg = _panel_instance.config();
      cfg.pin_cs = TFT_CS;
      cfg.pin_rst = TFT_RST;
      cfg.pin_busy = -1;
      cfg.panel_width = 240;
      cfg.panel_height = 320;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.offset_rotation = 0;
      cfg.readable = true;
      cfg.invert = true;
      cfg.rgb_order = true;
      cfg.dlen_16bit = false;
      cfg.bus_shared = true;
      _panel_instance.config(cfg);
    }
    {
      auto cfg = _light_instance.config();
      cfg.pin_bl = TFT_BL;
      cfg.invert = false;
      cfg.freq   = 44100;
      cfg.pwm_channel = 7;
      _light_instance.config(cfg);
      _panel_instance.setLight(&_light_instance);
    }
    setPanel(&_panel_instance);
  }
};

LGFX lcd;

// ─────────────────────────────────────────────────────────────
// Profiler state machine
// ─────────────────────────────────────────────────────────────
enum ProfilerState { PROFILER_IDLE, PROFILER_PRECHARGE, PROFILER_RUNNING, PROFILER_DONE, PROFILER_PC };

// ─────────────────────────────────────────────────────────────
// Shared data (core 0 writes, core 1 reads, mutex-guarded)
// ─────────────────────────────────────────────────────────────
#define CHART_MAX 6000

struct SharedData {
  float voltage;
  float current_ma;
  float charge_mah;
  float energy_mwh;
  float avg_ma;
  float avg_mw;

  float chart_data[CHART_MAX];
  int chart_head;
  int chart_count;

  ProfilerState state;
  int duration;
  int elapsed;
  float min_ma;
  float max_ma;
};

static SharedData sh;
static SemaphoreHandle_t sh_mutex;

// ─────────────────────────────────────────────────────────────
// Button debounce
// ─────────────────────────────────────────────────────────────
enum BtnState { B_RELEASED, B_DEBOUNCE_PRESS, B_PRESSED, B_DEBOUNCE_RELEASE };

struct Button {
  int pin;
  BtnState state;
  unsigned long t;
};

static Button btns[3] = {
  { BTN_UP,     B_RELEASED, 0 },
  { BTN_DOWN,   B_RELEASED, 0 },
  { BTN_SELECT, B_RELEASED, 0 },
};

static const unsigned long DEBOUNCE_MS = 50;

static bool debounce(Button *b) {
  unsigned long now = millis();
  bool low = (digitalRead(b->pin) == 0);
  switch (b->state) {
    case B_RELEASED:
      if (low) { b->state = B_DEBOUNCE_PRESS; b->t = now; }
      break;
    case B_DEBOUNCE_PRESS:
      if (now - b->t >= DEBOUNCE_MS) {
        if (low) { b->state = B_PRESSED; return true; }
        else { b->state = B_RELEASED; }
      } else if (!low) { b->state = B_RELEASED; }
      break;
    case B_PRESSED:
      if (!low) { b->state = B_DEBOUNCE_RELEASE; b->t = now; }
      break;
    case B_DEBOUNCE_RELEASE:
      if (now - b->t >= DEBOUNCE_MS) {
        b->state = low ? B_PRESSED : B_RELEASED;
      }
      break;
  }
  return false;
}

// ─────────────────────────────────────────────────────────────
// Formatters
// ─────────────────────────────────────────────────────────────
static void fmt_current(char *buf, size_t len, float ma) {
  if (ma < 0.999f)       snprintf(buf, len, "%.1fuA", ma * 1e3f);
  else if (ma < 999.9f)  snprintf(buf, len, "%.1fmA", ma);
  else                   snprintf(buf, len, "%.3fA",  ma / 1e3f);
}

static void fmt_charge(char *buf, size_t len, float mah) {
  if (mah < 0.999f)      snprintf(buf, len, "%.1fuAh", mah * 1e3f);
  else if (mah < 999.9f) snprintf(buf, len, "%.1fmAh", mah);
  else                   snprintf(buf, len, "%.3fAh",  mah / 1e3f);
}

static void fmt_energy(char *buf, size_t len, float mwh) {
  if (mwh < 0.999f)      snprintf(buf, len, "%.1fuWh", mwh * 1e3f);
  else if (mwh < 999.9f) snprintf(buf, len, "%.1fmWh", mwh);
  else                   snprintf(buf, len, "%.3fWh",  mwh / 1e3f);
}

static void fmt_power(char *buf, size_t len, float mw) {
  if (mw < 0.999f)       snprintf(buf, len, "%.1fuW", mw * 1e3f);
  else if (mw < 999.9f)  snprintf(buf, len, "%.1fmW", mw);
  else                   snprintf(buf, len, "%.3fW",  mw / 1e3f);
}

static void fmt_time(char *buf, size_t len, int sec) {
  snprintf(buf, len, "%02d:%02d:%02d", sec / 3600, (sec % 3600) / 60, sec % 60);
}

// ─────────────────────────────────────────────────────────────
// Globals shared between the normal profiler and PC Mode
// ─────────────────────────────────────────────────────────────
static float g_zero_offset_a = 0.0f;   // boot-time zero-load offset (A); PC Mode forwards it to the PC
static float g_shunt_ohms    = 0.0f;   // shunt value the INA228 library is configured with
static bool  g_bleeder_on    = true;   // bleeder state (PC Mode forces it off during a capture)

static volatile bool pc_exit_req = false;   // set by the UI when SELECT leaves PC Mode

static ProfilerState get_state() {
  xSemaphoreTake(sh_mutex, portMAX_DELAY);
  ProfilerState s = sh.state;
  xSemaphoreGive(sh_mutex);
  return s;
}

// Normal-profiler INA228 setup (Wire + INA228 library). Also used to restore the
// chip after PC Mode has re-programmed it.
static bool ina_configure(INA228 &ina) {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(800000);

  if (!ina.begin()) {
    return false;
  }

  ina.setMaxCurrentShunt(0.016, 10);
  ina.setDiagnoseAlertBit(INA228_DIAG_CONVERT_READY);
  ina.setBusVoltageConversionTime(INA228_50_us);
  ina.setShuntVoltageConversionTime(INA228_50_us);
  ina.setAverage(INA228_4_SAMPLES);
  ina.setADCRange(true);
  ina.setMode(INA228_MODE_CONT_SHUNT);

  g_shunt_ohms = ina.getShunt();
  Serial.printf("INA228 ADCRANGE after configure: %d\n", ina.getADCRange());
  return true;
}

static float ina_measure_bus(INA228 &ina) {
  ina.setMode(INA228_MODE_TRIG_BUS);
  delayMicroseconds(1000);
  float vbus = ina.getBusVoltage();
  ina.setMode(INA228_MODE_CONT_SHUNT);
  return vbus;
}

// ─────────────────────────────────────────────────────────────
// PC Mode: stream raw INA228 VSHUNT to a PC over USB-CDC
//
//   PC -> device:  'S' = start a capture, 'X' = stop it
//   device -> PC:  binary frames, little-endian, every frame starts with 0xA5
//
//     INFO  type 0x01, 22 bytes     once per capture, before any data
//     DATA  type 0x02, 14-byte header + 3 * count bytes
//                                   raw VSHUNT register bytes, MSB first
//     END   type 0x03, 22 bytes     once per capture, after the last DATA frame
//
//   DATA.first_idx is the running conversion-interval number of the first sample
//   in the frame, so the PC can see exactly which conversions were lost.
//   DATA.t_us is the ESP32 esp_timer time of the frame's first sample. The PC
//   uses it to calibrate the real sample period.
// ─────────────────────────────────────────────────────────────
#define PC_I2C_PORT           I2C_NUM_1   // Wire uses port 0
#define PC_I2C_HZ             800000

// VSHUNT conversion time code: 0=50us 1=84us 2=150us 3=280us 4=540us 5=1052us 6=2074us 7=4120us.
// A 3-byte read is ~48 us on the wire at 800 kHz, so 50 us conversions cannot be
// read one by one. 84 us (~11.9 kSps) leaves room for task + driver overhead.
#define PC_VSHUNT_CT_CODE     1
#define PC_SAMPLE_INTERVAL_US 84

#define PC_VBUS_CT_CODE       7           // 4120 us ...
#define PC_VBUS_AVG_CODE      3           // ... x 64 averages = ~264 ms, one time per capture

#define PC_PKT_SAMPLES        64          // samples per DATA frame
#define PC_RING_PKTS          64          // DATA frames buffered between I2C and USB
#define PC_TASK_PRIORITY      (configMAX_PRIORITIES - 3)
#define PC_TX_GIVEUP_MS       100         // host not reading: drop the rest of a frame after this
#define PC_TX_BUF_BYTES       16384

#define PC_FRAME_MAGIC        0xA5
#define PC_FRAME_INFO         0x01
#define PC_FRAME_DATA         0x02
#define PC_FRAME_END          0x03
#define PC_PROTOCOL_VERSION   1

// INA228 registers
#define INA_REG_CONFIG        0x00
#define INA_REG_ADC_CONFIG    0x01
#define INA_REG_VSHUNT        0x04
#define INA_REG_VBUS          0x05
#define INA_REG_DIAG_ALRT     0x0B

static const float pc_ct_us[8] = { 50.0f, 84.0f, 150.0f, 280.0f, 540.0f, 1052.0f, 2074.0f, 4120.0f };

struct __attribute__((packed)) PcInfoFrame {
  uint8_t magic;          // 0xA5
  uint8_t type;           // 0x01
  uint8_t version;
  uint8_t adcrange;       // INA228 CONFIG.ADCRANGE: 0 = +-163.84 mV, 1 = +-40.96 mV
  uint8_t ct_code;        // VSHUNT conversion time code
  uint8_t pkt_samples;    // max samples per DATA frame
  float   vbus_v;         // the one long-conversion bus voltage measurement
  float   shunt_ohms;
  float   nominal_ts_us;  // nominal sample period
  float   zero_offset_a;  // boot zero-load offset the normal profiler subtracts
};

struct __attribute__((packed)) PcDataFrame {
  uint8_t  magic;         // 0xA5
  uint8_t  type;          // 0x02
  uint16_t count;         // samples in this frame
  uint16_t seq;           // frame counter (gaps = frames dropped on the ESP32 side)
  uint32_t first_idx;     // conversion number of the first sample
  uint32_t t_us;          // esp_timer time (low 32 bits) of the first sample
  uint8_t  data[PC_PKT_SAMPLES * 3];
};

struct __attribute__((packed)) PcEndFrame {
  uint8_t  magic;         // 0xA5
  uint8_t  type;          // 0x03
  uint32_t total_edges;   // conversion intervals elapsed (legacy field name)
  uint32_t missed;        // conversions that could not be read
  uint32_t pkts_dropped;  // DATA frames discarded because the USB side was behind
  uint32_t alert_timeouts; // reserved for protocol compatibility
  uint32_t i2c_errors;    // 0xFFFFFFFF = INA228 did not respond, nothing was captured
};

#define PC_DATA_HDR_LEN 14
static_assert(sizeof(PcInfoFrame) == 22, "INFO frame size");
static_assert(sizeof(PcEndFrame) == 22, "END frame size");
static_assert(offsetof(PcDataFrame, data) == PC_DATA_HDR_LEN, "DATA header size");

static i2c_master_bus_handle_t pc_bus = nullptr;
static i2c_master_dev_handle_t pc_dev = nullptr;

static PcInfoFrame pc_info;
static PcEndFrame  pc_end;
static std::atomic<bool> pc_info_ready(false);
static std::atomic<bool> pc_end_ready(false);

// DATA frame ring. Producer = I2C task (core 0), consumer = USB task (core 1).
static PcDataFrame pc_ring[PC_RING_PKTS];
static uint32_t    pc_ring_ready_when[PC_RING_PKTS];   // pc_reads_done value at which the frame is complete
static std::atomic<uint32_t> pc_pkts_closed(0);
static std::atomic<uint32_t> pc_pkts_sent(0);

// Producer state
static PcDataFrame *pc_cur = nullptr;
static uint32_t pc_seq = 0;
static uint32_t pc_idx = 0;            // running conversion number
static uint32_t pc_issued = 0;         // reads started
static uint32_t pc_missed = 0;
static uint32_t pc_dropped = 0;
static uint32_t pc_issue_errors = 0;

// Written from the I2C completion callback
static volatile uint32_t pc_reads_done = 0;
static volatile uint32_t pc_cb_errors = 0;

// Host commands (set by the USB task, consumed by the I2C task)
static volatile bool pc_cmd_start = false;
static volatile bool pc_cmd_stop  = false;
static volatile bool pc_tx_quit   = false;
static volatile bool pc_tx_exited = false;

// i2c_master calls this when a queued transaction has finished
static bool IRAM_ATTR pc_i2c_done_cb(i2c_master_dev_handle_t dev,
                                     const i2c_master_event_data_t *evt,
                                     void *arg) {
  if (evt->event != I2C_EVENT_DONE) {
    pc_cb_errors = pc_cb_errors + 1;
  }
  pc_reads_done = pc_reads_done + 1;
  return false;   // no higher-priority task was woken
}
static void pc_init_data_slot(PcDataFrame *pkt) {
  pkt->magic = PC_FRAME_MAGIC;
  pkt->type  = PC_FRAME_DATA;
  pkt->count = 0;
}
// ── i2c_master bus + blocking-style helpers for setup ────────

static bool pc_i2c_open() {
  Wire.end();   // release the pins and I2C port 0 from the Arduino driver

  i2c_master_bus_config_t bus_cfg;
  memset(&bus_cfg, 0, sizeof(bus_cfg));
  bus_cfg.i2c_port = PC_I2C_PORT;
  bus_cfg.sda_io_num = (gpio_num_t)I2C_SDA;
  bus_cfg.scl_io_num = (gpio_num_t)I2C_SCL;
  bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
  bus_cfg.glitch_ignore_cnt = 7;
  bus_cfg.intr_priority = 3;
  bus_cfg.trans_queue_depth = 8;          // non-zero = asynchronous transactions
  bus_cfg.flags.enable_internal_pullup = true;
  if (i2c_new_master_bus(&bus_cfg, &pc_bus) != ESP_OK) {
    pc_bus = nullptr;
    return false;
  }

  i2c_device_config_t dev_cfg;
  memset(&dev_cfg, 0, sizeof(dev_cfg));
  dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  dev_cfg.device_address = INA228_ADDR;
  dev_cfg.scl_speed_hz = PC_I2C_HZ;
  if (i2c_master_bus_add_device(pc_bus, &dev_cfg, &pc_dev) != ESP_OK) {
    pc_dev = nullptr;
    i2c_del_master_bus(pc_bus);
    pc_bus = nullptr;
    return false;
  }

  i2c_master_event_callbacks_t callbacks;
  memset(&callbacks, 0, sizeof(callbacks));
  callbacks.on_trans_done = pc_i2c_done_cb;
  if (i2c_master_register_event_callbacks(pc_dev, &callbacks, nullptr) != ESP_OK) {
    i2c_master_bus_rm_device(pc_dev);
    pc_dev = nullptr;
    i2c_del_master_bus(pc_bus);
    pc_bus = nullptr;
    return false;
  }
  return true;
}

static void pc_i2c_close() {
  if (pc_dev != nullptr) {
    i2c_master_bus_rm_device(pc_dev);
    pc_dev = nullptr;
  }
  if (pc_bus != nullptr) {
    i2c_del_master_bus(pc_bus);
    pc_bus = nullptr;
  }
}

// The bus is in asynchronous mode, so each helper queues one transaction and then
// waits for it. Buffers are static or outlive the wait.

static bool ina_write16(uint8_t reg, uint16_t value) {
  static uint8_t buf[3];
  buf[0] = reg;
  buf[1] = (uint8_t)(value >> 8);
  buf[2] = (uint8_t)(value & 0xFF);

  uint32_t errors_before = pc_cb_errors;
  if (i2c_master_transmit(pc_dev, buf, sizeof(buf), 50) != ESP_OK) return false;
  if (i2c_master_bus_wait_all_done(pc_bus, 100) != ESP_OK) return false;
  return pc_cb_errors == errors_before;
}

// Writes only the register pointer. After this, plain reads return that register.
static bool ina_set_pointer(uint8_t reg) {
  static uint8_t buf;
  buf = reg;

  uint32_t errors_before = pc_cb_errors;
  if (i2c_master_transmit(pc_dev, &buf, 1, 50) != ESP_OK) return false;
  if (i2c_master_bus_wait_all_done(pc_bus, 100) != ESP_OK) return false;
  return pc_cb_errors == errors_before;
}

static bool ina_read(uint8_t reg, uint8_t *out, size_t len) {
  static uint8_t reg_buf;
  reg_buf = reg;

  uint32_t errors_before = pc_cb_errors;
  if (i2c_master_transmit_receive(pc_dev, &reg_buf, 1, out, len, 50) != ESP_OK) return false;
  if (i2c_master_bus_wait_all_done(pc_bus, 100) != ESP_OK) return false;
  return pc_cb_errors == errors_before;
}

// One stable, long-conversion bus voltage reading (triggered, single shot)
static bool pc_measure_vbus(float *vbus_v, uint8_t *adcrange) {
  uint8_t b[3];

  // Force ADCRANGE = 1 (+-40.96 mV). CONFIG bit 4 is ADCRANGE; all other bits stay at their defaults.
  if (!ina_write16(INA_REG_CONFIG, 0x0010)) return false;

  // Read it back so the INFO frame reports what the chip is really using.
  if (!ina_read(INA_REG_CONFIG, b, 2)) return false;
  uint16_t config = ((uint16_t)b[0] << 8) | b[1];
  *adcrange = (config >> 4) & 0x01;

  // Stop the profiler's continuous conversions, then clear any stale CNVRF flag
  if (!ina_write16(INA_REG_ADC_CONFIG, 0x0000)) return false;
  vTaskDelay(pdMS_TO_TICKS(2));
  if (!ina_read(INA_REG_DIAG_ALRT, b, 2)) return false;

  // MODE 0x1 = triggered bus voltage only; writing it starts the conversion
  uint16_t adc_cfg = ((uint16_t)0x1 << 12)
                   | ((uint16_t)PC_VBUS_CT_CODE << 9)
                   | (uint16_t)PC_VBUS_AVG_CODE;
  if (!ina_write16(INA_REG_ADC_CONFIG, adc_cfg)) return false;

  uint32_t t_start = millis();
  while (true) {
    vTaskDelay(pdMS_TO_TICKS(5));
    if (!ina_read(INA_REG_DIAG_ALRT, b, 2)) return false;
    uint16_t diag = ((uint16_t)b[0] << 8) | b[1];
    if (diag & 0x0002) break;                    // CNVRF: conversion done
    if (millis() - t_start > 1000) return false;
  }

  if (!ina_read(INA_REG_VBUS, b, 3)) return false;
  uint32_t raw = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
  *vbus_v = (float)(raw >> 4) * 195.3125e-6f;    // 20-bit value, 195.3125 uV/LSB
  return true;
}

// ── Producer: ring handling ──────────────────────────────────

// Hand the current frame to the USB task and start a fresh one
static void pc_close_packet() {
  if (pc_cur->count == 0) return;

  pc_cur->seq = (uint16_t)pc_seq;
  pc_seq++;

  uint32_t closed = pc_pkts_closed.load(std::memory_order_relaxed);
  uint32_t sent = pc_pkts_sent.load(std::memory_order_acquire);

  // Pending frames + the one being filled must fit in the ring
  if (closed - sent >= PC_RING_PKTS - 1) {
    pc_dropped++;          // USB side is behind: discard this frame, reuse the slot
    pc_init_data_slot(pc_cur);
    return;
  }

  pc_ring_ready_when[closed % PC_RING_PKTS] = pc_issued;
  pc_pkts_closed.store(closed + 1, std::memory_order_release);

  pc_cur = &pc_ring[(closed + 1) % PC_RING_PKTS];
  pc_init_data_slot(pc_cur);
}

// Runs at high priority until the host sends 'X' or SELECT is pressed.
// Reads VSHUNT on the configured conversion interval, independently of ALERT.
static void pc_stream_loop() {
  int64_t next_sample_us = esp_timer_get_time() + PC_SAMPLE_INTERVAL_US;

  while (!pc_cmd_stop && !pc_exit_req) {
    int64_t now = esp_timer_get_time();
    while (now < next_sample_us) {
      delayMicroseconds((uint32_t)(next_sample_us - now));
      now = esp_timer_get_time();
    }

    uint32_t n_new = 1 + (uint32_t)((now - next_sample_us) / PC_SAMPLE_INTERVAL_US);
    next_sample_us += (int64_t)n_new * PC_SAMPLE_INTERVAL_US;
    pc_idx += n_new;

    // 2. Intervals missed while the task was busy: close the frame to preserve indices
    if (n_new > 1) {
      pc_missed += n_new - 1;
      pc_close_packet();
    }

    uint32_t now_us = (uint32_t)esp_timer_get_time();

    // 3. First sample of a frame: record its index and actual read timestamp
    if (pc_cur->count == 0) {
      pc_cur->first_idx = pc_idx;
      pc_cur->t_us = now_us;
    }

    // 4. Read VSHUNT. The register pointer is already parked there.
    esp_err_t err = i2c_master_receive(pc_dev, &pc_cur->data[pc_cur->count * 3], 3, 5);
    if (err != ESP_OK) {
      pc_issue_errors++;
      pc_missed++;
      pc_close_packet();
      continue;
    }
    pc_issued++;
    if (i2c_master_bus_wait_all_done(pc_bus, 5) != ESP_OK) {
      pc_issue_errors++;
      pc_missed++;
      break;
    }
    pc_cur->count++;

    if (pc_cur->count >= PC_PKT_SAMPLES) {
      pc_close_packet();
    }
  }
}

static void pc_report_failure() {
  pc_end.magic = PC_FRAME_MAGIC;
  pc_end.type = PC_FRAME_END;
  pc_end.total_edges = 0;
  pc_end.missed = 0;
  pc_end.pkts_dropped = 0;
  pc_end.alert_timeouts = 0;
  pc_end.i2c_errors = 0xFFFFFFFFu;
  pc_end_ready.store(true, std::memory_order_release);
}

// One full capture, from the host's 'S' to its 'X'
static void pc_capture() {
  pc_cmd_stop = false;
  pc_info_ready.store(false);
  pc_end_ready.store(false);

  pc_seq = 0;
  pc_idx = 0;
  pc_issued = 0;
  pc_missed = 0;
  pc_dropped = 0;
  pc_issue_errors = 0;
  pc_cb_errors = 0;

  // 1. A single long-conversion bus voltage measurement
  float vbus_v = 0.0f;
  uint8_t adcrange = 1;
  if (!pc_measure_vbus(&vbus_v, &adcrange)) {
    pc_report_failure();
    return;
  }
uint8_t b[3];
  // 2. Continuous VSHUNT-only conversions, then park the register pointer on
  //    VSHUNT so reads need no address byte. Sampling is timed independently of ALERT.
  uint16_t adc_cfg = ((uint16_t)0xA << 12) | ((uint16_t)PC_VSHUNT_CT_CODE << 6);   // MODE 0xA, AVG = 1
bool ok = ina_write16(INA_REG_DIAG_ALRT, 0x4000)       // CNVR diagnostic output; not used for sample timing
       && ina_write16(INA_REG_ADC_CONFIG, adc_cfg)
       && ina_read(INA_REG_DIAG_ALRT, b, 2)
       && ina_set_pointer(INA_REG_VSHUNT);
  if (!ok) {
    pc_report_failure();
    return;
  }
  // 3. Tell the host what it is about to receive
  pc_info.magic = PC_FRAME_MAGIC;
  pc_info.type = PC_FRAME_INFO;
  pc_info.version = PC_PROTOCOL_VERSION;
  pc_info.adcrange = adcrange;
  pc_info.ct_code = PC_VSHUNT_CT_CODE;
  pc_info.pkt_samples = PC_PKT_SAMPLES;
  pc_info.vbus_v = vbus_v;
  pc_info.shunt_ohms = g_shunt_ohms;
  pc_info.nominal_ts_us = pc_ct_us[PC_VSHUNT_CT_CODE];
  pc_info.zero_offset_a = g_zero_offset_a;
  pc_info_ready.store(true, std::memory_order_release);

  // 4. Stream
  pc_reads_done = 0;
  pc_cur = &pc_ring[pc_pkts_closed.load() % PC_RING_PKTS];
  pc_init_data_slot(pc_cur);

  TaskHandle_t idle0 = xTaskGetIdleTaskHandleForCore(0);   // older IDF: xTaskGetIdleTaskHandleForCPU(0)
  esp_task_wdt_delete(idle0);

  UBaseType_t old_priority = uxTaskPriorityGet(NULL);
  vTaskPrioritySet(NULL, PC_TASK_PRIORITY);
  pc_stream_loop();
  i2c_master_bus_wait_all_done(pc_bus, 100);
  pc_close_packet();
  vTaskPrioritySet(NULL, old_priority);

  esp_task_wdt_add(idle0);

  // 5. Idle the INA228 (MODE 0 = shutdown) and report the totals
  ina_write16(INA_REG_ADC_CONFIG, 0x0000);

  pc_end.magic = PC_FRAME_MAGIC;
  pc_end.type = PC_FRAME_END;
  pc_end.total_edges = pc_idx;
  pc_end.missed = pc_missed;
  pc_end.pkts_dropped = pc_dropped;
  pc_end.alert_timeouts = 0;
  pc_end.i2c_errors = pc_cb_errors + pc_issue_errors;
  pc_end_ready.store(true, std::memory_order_release);
}

// ── USB side (core 1) ────────────────────────────────────────

static void pc_tx_write(const uint8_t *data, size_t len) {
  size_t offset = 0;
  uint32_t t_start = millis();

  while (offset < len) {
    size_t written = Serial.write(data + offset, len - offset);
    offset += written;
    if (written == 0) {
      if (millis() - t_start > PC_TX_GIVEUP_MS) return;   // host is not reading
      vTaskDelay(1);
    }
  }
}

static void pc_tx_task(void *) {
  while (!pc_tx_quit) {
    // Host commands
    while (Serial.available() > 0) {
      int c = Serial.read();
      if (c == 'S') pc_cmd_start = true;
      if (c == 'X') pc_cmd_stop = true;
    }

    bool did_work = false;

    // INFO frame goes out before any data
    if (pc_info_ready.load(std::memory_order_acquire)) {
      pc_tx_write((const uint8_t *)&pc_info, sizeof(pc_info));
      pc_info_ready.store(false);
      did_work = true;
    }

    // Read the END flag first: if it is set, the final DATA frame is already counted
    bool end_pending = pc_end_ready.load(std::memory_order_acquire);

    // DATA frames whose reads have all completed
    uint32_t closed = pc_pkts_closed.load(std::memory_order_acquire);
    uint32_t sent = pc_pkts_sent.load(std::memory_order_relaxed);
    while (sent != closed) {
      uint32_t slot = sent % PC_RING_PKTS;
      if ((int32_t)(pc_reads_done - pc_ring_ready_when[slot]) < 0) break;

      PcDataFrame *frame = &pc_ring[slot];
      pc_tx_write((const uint8_t *)frame, PC_DATA_HDR_LEN + frame->count * 3);

      sent++;
      pc_pkts_sent.store(sent, std::memory_order_release);
      did_work = true;
    }

    // END frame once everything before it has gone out
    if (end_pending && sent == closed) {
      pc_tx_write((const uint8_t *)&pc_end, sizeof(pc_end));
      pc_end_ready.store(false);
      did_work = true;
    }

    if (!did_work) {
      vTaskDelay(1);
    }
  }

  pc_tx_exited = true;
  vTaskDelete(NULL);
}

// ── PC Mode session, entered from the INA228 task ────────────

static void pc_mode_run() {
  // The bleeder would show up as DUT current, so keep it off for the whole session
  digitalWrite(BLEEDER_SW, LOW);
  g_bleeder_on = false;

  bool bus_ok = pc_i2c_open();
  if (!bus_ok) {
    Serial.println("PC mode: i2c_master init failed");
  }

  pc_cmd_start = false;
  pc_cmd_stop = false;
  pc_tx_quit = false;
  pc_tx_exited = false;
  pc_info_ready.store(false);
  pc_end_ready.store(false);
  xTaskCreatePinnedToCore(pc_tx_task, "pc_tx", 4096, NULL, 3, NULL, 1);

  while (!pc_exit_req) {
    if (pc_cmd_start) {
      pc_cmd_start = false;
      if (bus_ok) {
        pc_capture();
      } else {
        pc_report_failure();
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }

  // Leaving PC Mode
  pc_tx_quit = true;
  while (!pc_tx_exited) {
    vTaskDelay(1);
  }
  pc_pkts_sent.store(pc_pkts_closed.load());             // forget anything that was never sent
  pc_info_ready.store(false);
  pc_end_ready.store(false);

  if (bus_ok) {
    pc_i2c_close();
  }
}

// ─────────────────────────────────────────────────────────────
// Core 0: INA228 sampling task
// ─────────────────────────────────────────────────────────────
static void ina228_task(void *) {
  INA228 ina_core(INA228_ADDR);
  if (!ina_configure(ina_core)) {
    Serial.println("INA228 not found on core 0!");
    while (1) vTaskDelay(1000 / portTICK_PERIOD_MS);
  }

// Declare the offset variable natively for the task scope
  float zero_offset_a = 0.0f;

  // Zero-load calibration
 /* {
    // 1. Keep the chip in continuous mode so it constantly takes fresh samples
    ina_core.setMode(INA228_MODE_CONT_SHUNT);

    // 2. Allow the NMOS bleeder a half-second to physically drain the line to 0.00V
    vTaskDelay(pdMS_TO_TICKS(500));

    float acc = 0;
    const int N = 10; // 10 samples of 1024 averages is plenty
    for (int i = 0; i < N; i++) {
      // 1024 averages @ 50us = ~51.2ms per conversion.
      // Delaying 60ms guarantees you read a brand new sample every iteration.
      vTaskDelay(pdMS_TO_TICKS(60));
      acc += ina_core.getCurrent();
    }
    
    zero_offset_a = acc / (float)N;
    g_zero_offset_a = zero_offset_a;   // PC Mode forwards this to the PC
    Serial.printf("INA228 zero offset: %.3f uA\n", zero_offset_a * 1e6f);
  }*/

  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t interval = pdMS_TO_TICKS(100);

while (true) {
    vTaskDelayUntil(&last_wake, interval);

    // PC Mode takes over the I2C bus (i2c_master) until SELECT is pressed,
    // then the INA228 is put back into its normal profiler configuration.
    if (get_state() == PROFILER_PC) {
      pc_exit_req = false;
      pc_mode_run();
      ina_configure(ina_core);
      last_wake = xTaskGetTickCount();
      continue;
    }

    ProfilerState sampled_state = get_state();
    float vbus = sampled_state == PROFILER_RUNNING ? 0.0f : ina_measure_bus(ina_core);
    float iamps = ina_core.getCurrent() - zero_offset_a;
    float ima = iamps * 1000.0f;

    if (sampled_state != PROFILER_RUNNING && vbus < THRESHOLD_VL && !g_bleeder_on) {
      digitalWrite(BLEEDER_SW, HIGH);
      g_bleeder_on = true;
    } else if (sampled_state != PROFILER_RUNNING && vbus > THRESHOLD_VH && g_bleeder_on) {
      digitalWrite(BLEEDER_SW, LOW);
      g_bleeder_on = false;
    }

    xSemaphoreTake(sh_mutex, portMAX_DELAY);
    
    // Handle the precharge -> running transition safely on Core 0
    if (sh.state == PROFILER_PRECHARGE) {
      ina_core.setAccumulation(1); // Reset the internal charge register
      sh.state = PROFILER_RUNNING;
      sh.voltage = vbus;
      sh.chart_head = 0;
      sh.chart_count = 0;
      sh.min_ma = ima; // Seed with current reading to fix autoranging
      sh.max_ma = ima; // Seed with current reading to fix autoranging
      sh.elapsed = 0;
      sh.charge_mah = 0;
      sh.energy_mwh = 0;
      sh.avg_ma = 0;
      sh.avg_mw = 0;
    }

    ProfilerState current_state = sh.state;
    if (current_state == PROFILER_IDLE || current_state == PROFILER_PRECHARGE) {
      sh.voltage = vbus;
    }
    sh.current_ma = ima;

    if (current_state == PROFILER_RUNNING) {
      sh.chart_data[sh.chart_head] = ima;
      sh.chart_head = (sh.chart_head + 1) % CHART_MAX;
      if (sh.chart_count < CHART_MAX) sh.chart_count = sh.chart_count + 1;
      if (ima < sh.min_ma) sh.min_ma = ima;
      if (ima > sh.max_ma) sh.max_ma = ima;
      sh.elapsed = sh.elapsed + 1;

      if (sh.elapsed >= sh.duration * 10) {
        float charge_c = ina_core.getCharge();
        float final_vbus = ina_measure_bus(ina_core);
        float average_vbus = (sh.voltage + final_vbus) * 0.5f;
        sh.charge_mah = charge_c / 3.6f;
        sh.energy_mwh = (charge_c * average_vbus) / 3.6f;
        if (sh.duration > 0) {
          sh.avg_ma = (sh.charge_mah * 3600.0f) / (float)sh.duration;
          sh.avg_mw = (sh.energy_mwh * 3600.0f) / (float)sh.duration;
        }
        sh.state = PROFILER_DONE;
      }
    }

    xSemaphoreGive(sh_mutex);
  }
}

// ─────────────────────────────────────────────────────────────
// Core 1: Display + UI task
// ─────────────────────────────────────────────────────────────

// 4-bit full-screen sprite palette indices
enum {
  PAL_BLACK, PAL_GRAY, PAL_BLUE, PAL_GREEN, PAL_YELLOW, PAL_RED,
  PAL_WHITE, PAL_DGRID, PAL_DIV, PAL_ALARM
};

// Layout
#define CHART_X  14
#define CHART_Y  58
#define CHART_W  292
#define CHART_H  160

static LGFX_Sprite fb(&lcd);
static bool alarm_active = false;
static bool pc_screen_drawn = false;

static void init_fb() {
  fb.setColorDepth(4);
  fb.createSprite(320, 240);
  fb.setPaletteColor(PAL_BLACK, 0x000000);
  fb.setPaletteColor(PAL_GRAY,  0xBCBCBC);
  fb.setPaletteColor(PAL_BLUE,  0x40CEFF);
  fb.setPaletteColor(PAL_GREEN, 0x40FF5F);
  fb.setPaletteColor(PAL_YELLOW,0xE7FF40);
  fb.setPaletteColor(PAL_RED, 0xFF7777);
  fb.setPaletteColor(PAL_WHITE, 0xFFFFFF);
  fb.setPaletteColor(PAL_DGRID, 0x333333);
  fb.setPaletteColor(PAL_DIV,   0x444444);
  fb.setPaletteColor(PAL_ALARM, 0xFF0000);
  fb.setFont(&fonts::Font2);
  fb.setTextSize(1);
}

static void render_frame() {
  char buf[48];

  // 1. Lock the mutex while we compute and draw to the RAM sprite buffer
  xSemaphoreTake(sh_mutex, portMAX_DELAY);

  fb.fillSprite(PAL_BLACK);

  // ── Static labels ──
  fb.setTextColor(PAL_GRAY);
  fb.setCursor(220, 2); fb.print("INST:");
  fb.setCursor(48, 2);  fb.print("AVG:");
  fb.setCursor(5, 20);  fb.print("TOTAL:");
  fb.setCursor(130, 20); fb.print("TIME:");

  fb.drawFastHLine(0, 55, 320, PAL_DIV);
  fb.drawFastHLine(0, 56, 320, PAL_DIV);

  // ── Dynamic text values ──
  fb.setTextColor(PAL_BLUE);
  fb.setCursor(5, 2); snprintf(buf, sizeof(buf), "%.2fV", sh.voltage); fb.print(buf);

  fmt_current(buf, sizeof(buf), sh.current_ma);
  fb.setTextColor(PAL_GREEN);
  fb.setCursor(250, 2); fb.print(buf);

  fmt_charge(buf, sizeof(buf), sh.charge_mah);
  fb.setTextColor(PAL_YELLOW);
  fb.setCursor(55, 20); fb.print(buf);

  fmt_energy(buf, sizeof(buf), sh.energy_mwh);
  fb.setTextColor(PAL_RED);
  fb.setCursor(240, 20); fb.print(buf);

  fmt_current(buf, sizeof(buf), sh.avg_ma);
  fb.setTextColor(PAL_GREEN);
  fb.setCursor(80, 2); fb.print(buf);

  fmt_power(buf, sizeof(buf), sh.avg_mw);
  fb.setTextColor(PAL_GREEN);
  fb.setCursor(140, 2); fb.print(buf);

  int remaining = 0;
  if (sh.state == PROFILER_RUNNING)
    remaining = sh.duration - sh.elapsed / 10;
  if (remaining < 0) remaining = 0;
  fmt_time(buf, sizeof(buf), remaining);
  fb.setTextColor(PAL_GRAY);
  fb.setCursor(170, 20); fb.print(buf);

  // ── Status line ──
  fb.setTextColor(PAL_YELLOW);
  fb.setCursor(5, 40);
  switch (sh.state) {
    case PROFILER_IDLE:
      if (sh.duration == 0) {
        snprintf(buf, sizeof(buf), "PC MODE  [UP/DOWN]  [SELECT=START]");
      } else {
        snprintf(buf, sizeof(buf), "DURATION: %ds  [UP/DOWN]  [SELECT=START]", sh.duration);
      }
      break;
    case PROFILER_PRECHARGE: snprintf(buf, sizeof(buf), "PRECHARGING..."); break;
    case PROFILER_RUNNING:   snprintf(buf, sizeof(buf), "PROFILER RUNNING"); break;
    case PROFILER_DONE:      snprintf(buf, sizeof(buf), "COMPLETE  [SELECT=RESET]"); break;
    case PROFILER_PC:        snprintf(buf, sizeof(buf), "PC MODE"); break;
  }
  fb.print(buf);

  // ── Chart ──
  if (sh.state != PROFILER_IDLE && sh.chart_count >= 2) {
    float y_lo = sh.min_ma;
    float y_hi = sh.max_ma;
    float pad = (y_hi - y_lo) * 0.1f;

    // Floor scales with the signal itself: 5% of y_hi, so a 200uA-range
    // chart gets ~10uA of headroom and a 200mA-range chart gets ~10mA,
    // instead of one fixed constant fighting both scales.
    float floor_pad = y_hi * 0.05f;
    if (floor_pad < 0.001f) floor_pad = 0.001f;  // 1uA absolute floor for near-zero y_hi (avoids a dead-flat chart)
    if (pad < floor_pad) pad = floor_pad;

    y_lo -= pad; if (y_lo < 0) y_lo = 0;
    y_hi += pad; if (y_hi < 0.001f) y_hi = 0.001f;
    float y_range = y_hi - y_lo;

    int count = sh.chart_count;
    int step = (count > CHART_W) ? (count / CHART_W + 1) : 1;
    int draw_n = count / step;
    if (draw_n < 2) { step = 1; draw_n = count; }
    if (draw_n > CHART_W) draw_n = CHART_W;

    // Grid
    for (int i = 1; i < 6; i++)
      fb.drawFastHLine(CHART_X, CHART_Y + CHART_H * i / 6, CHART_W, PAL_DGRID);
    fb.drawRect(CHART_X, CHART_Y, CHART_W, CHART_H, PAL_WHITE);
// --- NEW: Axis Labels ---
    fb.setTextColor(PAL_GRAY);
    char lbl[16];
    
    // Y-Axis High
    fmt_current(lbl, sizeof(lbl), y_hi);
    fb.setCursor(CHART_X + 4, CHART_Y + 4);
    fb.print(lbl);

    // Y-Axis Low
    fmt_current(lbl, sizeof(lbl), y_lo);
    fb.setCursor(CHART_X + 4, CHART_Y + CHART_H - 12);
    fb.print(lbl);

    // X-Axis Left (0s)
    fb.setCursor(CHART_X, CHART_Y + CHART_H + 4);
    fb.print("0s");

    // X-Axis Right (Duration)
    snprintf(lbl, sizeof(lbl), "%ds", sh.duration);
    fb.setCursor(CHART_X + CHART_W - 25, CHART_Y + CHART_H + 4);
    fb.print(lbl);
    // ------------------------
    // Line
    int idx = (sh.chart_head - count + CHART_MAX) % CHART_MAX;
    int prev_x = -1, prev_y = -1;
    for (int i = 0; i < draw_n; i++) {
      int di = (idx + i * step) % CHART_MAX;
      float val = sh.chart_data[di];
      int x = CHART_X + i * (CHART_W - 1) / (draw_n - 1);
      int y = CHART_Y + CHART_H - 3 - (int)((val - y_lo) / y_range * (CHART_H - 5));
      if (y < CHART_Y) y = CHART_Y;
      if (y >= CHART_Y + CHART_H) y = CHART_Y + CHART_H - 1;
      if (prev_x >= 0) fb.drawLine(prev_x, prev_y, x, y, PAL_GREEN);
      prev_x = x; prev_y = y;
    }
  }

  // 2. Unlock the mutex NOW, freeing Core 0 to continue sampling INA228 data
  xSemaphoreGive(sh_mutex);

  // 3. Push via DMA — waitDMA first to sync previous transfer
  lcd.waitDMA();
  lcd.startWrite();
  fb.pushSprite(&lcd, 0, 0);
  lcd.endWrite();
}

static void display_task(void *) {
  lcd.begin();
  lcd.setRotation(1);
  lcd.setBrightness(128);
  lcd.fillScreen(TFT_BLACK);
  init_fb();

  pinMode(NEOPIXEL_PIN, OUTPUT);
  digitalWrite(NEOPIXEL_PIN, LOW);
  neopixel_set(0, 0, 0);

  // Initial frame (no snapshot needed anymore)
  render_frame();

  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t interval = pdMS_TO_TICKS(33);

  while (true) {
    vTaskDelayUntil(&last_wake, interval);

    // ── LM66200 fault monitoring ──
    bool fault = (digitalRead(LM66200_ST) == 0);

    if (fault && !alarm_active) {
      alarm_active = true;
      render_alarm();
      neopixel_set(255, 0, 0);
      continue;
    }

    if (!fault && alarm_active) {
      alarm_active = false;
      neopixel_set(0, 0, 0);
      pc_screen_drawn = false;   // redraw whatever screen was showing before the fault
    }

    if (alarm_active) continue;

    handle_buttons();

    if (get_state() == PROFILER_PC) {
      // PC Mode: draw "PC Mode" once and nothing else
      if (!pc_screen_drawn) {
        render_pc_mode();
        pc_screen_drawn = true;
      }
    } else {
      pc_screen_drawn = false;

      // Render the frame using the global data
      render_frame();
    }
  }
}
static void render_pc_mode() {
  fb.fillSprite(PAL_BLACK);
  fb.setFont(&fonts::Font4);
  fb.setTextSize(2);
  fb.setTextColor(PAL_WHITE);
  fb.setTextDatum(lgfx::middle_center);
  fb.drawString("PC Mode", 160, 120);

  // Put back what render_frame() expects
  fb.setTextDatum(lgfx::top_left);
  fb.setFont(&fonts::Font2);
  fb.setTextSize(1);

  lcd.waitDMA();
  lcd.startWrite();
  fb.pushSprite(&lcd, 0, 0);
  lcd.endWrite();
}

static void render_alarm() {
  fb.fillSprite(PAL_ALARM);
  fb.setTextColor(PAL_WHITE);
  fb.setCursor(20, 100); fb.print("REVERSE");
  fb.setCursor(20, 130); fb.print("POLARITY");
  fb.setCursor(20, 160); fb.print("FAULT!");

  lcd.waitDMA();
  lcd.startWrite();
  fb.pushSprite(&lcd, 0, 0);
  lcd.endWrite();
}

static void handle_buttons() {
  bool up = debounce(&btns[0]);
  bool down = debounce(&btns[1]);
  bool sel = debounce(&btns[2]);

  xSemaphoreTake(sh_mutex, portMAX_DELAY);

  if (sh.state == PROFILER_IDLE) {
    // duration == 0 is the "PC Mode" menu entry, one step below 15 s
    if (up) {
      if (sh.duration == 0) sh.duration = 15;
      else if (sh.duration < 600) sh.duration += 15;
    }
    if (down) {
      if (sh.duration > 15) sh.duration -= 15;
      else if (sh.duration == 15) sh.duration = 0;
    }
    if (sel) {
      if (sh.duration == 0) {
        sh.state = PROFILER_PC;
      } else {
        sh.state = PROFILER_PRECHARGE;
        sh.chart_head = 0;
        sh.chart_count = 0;
      }
    }
  } else if (sh.state == PROFILER_PC) {
    if (sel) {
      sh.state = PROFILER_IDLE;   // menu comes back on "PC Mode"
      pc_exit_req = true;
    }
  } else if (sh.state == PROFILER_DONE) {
    if (sel) {
      sh.state = PROFILER_IDLE;
      sh.duration = 15;
      sh.charge_mah = 0;
      sh.energy_mwh = 0;
      sh.avg_ma = 0;
      sh.avg_mw = 0;
    }
  }

  xSemaphoreGive(sh_mutex);
}

void setup() {
  Serial.setTxBufferSize(PC_TX_BUF_BYTES);   // must be called before begin()
  Serial.begin(115200);
  //delay(500);
  pinMode(LM66200_OFF, OUTPUT);
  digitalWrite(LM66200_OFF, LOW);
  
  pinMode(LM66200_ST, INPUT_PULLUP);

  pinMode(BTN_UP, INPUT_PULLUP);
  pinMode(BTN_DOWN, INPUT_PULLUP);
  pinMode(BTN_SELECT, INPUT_PULLUP);
  pinMode(BLEEDER_SW, OUTPUT);
  digitalWrite(BLEEDER_SW, HIGH);
  delay(50);
  sh_mutex = xSemaphoreCreateMutex();
  sh.state = PROFILER_IDLE;
  sh.duration = 15;

  xTaskCreatePinnedToCore(ina228_task, "ina228", 6144, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(display_task, "display", 8192, NULL, 1, NULL, 1);
}

void loop() {
  vTaskDelete(NULL);
}