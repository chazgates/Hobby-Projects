#include <SPI.h>
#include <ADF4350.h>
#include <AD9834.h>
#include <driver/i2s.h>

// ----------------------------
// Locked stream parameters (must match Python)
// ----------------------------
static const uint32_t SAMPLE_RATE = 8000;        // Hz
static const uint16_t FRAMES_PER_PACKET = 256;   // frames
static const uint16_t PAYLOAD_BYTES = FRAMES_PER_PACKET * 4; // I16,Q16 => 4 bytes/frame
static const uint8_t  SYNC0 = 0x55;
static const uint8_t  SYNC1 = 0xAA;
static const uint8_t  TYPE_TXAUDIO = 0x02;

// Python default has CRC enabled. Keep this true to match.
static const bool USE_CRC16 = true;

// ----------------------------
// Reference clocks
// ----------------------------
#define PLL_REFERENCE_FREQ_MHZ     10
#define AD9834_REFERENCE_FREQ_MHZ  75  // if your lib needs it; kept for context

// ----------------------------
// Pin Definitions (your pinout, only change: GPIO5 -> GPIO21 for ADF1 LE)
// ----------------------------
// ADF4350 #1
#define ADF4350_1_LE_PIN 21   // CHANGED from 5 -> 21
#define ADF4350_1_CE_PIN 16
#define ADF4350_1_LD_PIN 34

// ADF4350 #2
#define ADF4350_2_LE_PIN 13
#define ADF4350_2_CE_PIN 17
#define ADF4350_2_LD_PIN 35

// AD9834
#define AD9834_FSYNC_PIN 15

// I2S DAC (TX)
#define I2S_DAC_BCLK 26
#define I2S_DAC_WCLK 25
#define I2S_DAC_DOUT 22

// RF Relay
#define RF_RELAY_PIN 33
#define PA_Relay_PIN 4

// ----------------------------
// Devices
// ----------------------------
ADF4350 ADF1(ADF4350_1_LE_PIN);
ADF4350 ADF2(ADF4350_2_LE_PIN);
AD9834 *DDS = nullptr;

// ----------------------------
// Simple state machine
// ----------------------------
enum Mode {
  MODE_IDLE = 0,
  MODE_TX_STREAM = 1,
};
static volatile Mode g_mode = MODE_IDLE;

// ----------------------------
// I2S DAC config (8 kHz stereo, 16-bit)
// ----------------------------
static const i2s_port_t I2S_PORT_DAC = I2S_NUM_0;

i2s_config_t i2s_dac_config = {
  .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
  .sample_rate = (int)SAMPLE_RATE,
  .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
  .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,       // stereo LR
  .communication_format = I2S_COMM_FORMAT_STAND_I2S,
  .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
  .dma_buf_count = 8,
  .dma_buf_len = 256,                                 // frames per DMA buffer (reasonable)
  .use_apll = false,                                  // keep simple/stable for bring-up
  .tx_desc_auto_clear = true,
  .fixed_mclk = 0
};

i2s_pin_config_t i2s_dac_pins = {
  .bck_io_num = I2S_DAC_BCLK,
  .ws_io_num = I2S_DAC_WCLK,
  .data_out_num = I2S_DAC_DOUT,
  .data_in_num = I2S_PIN_NO_CHANGE
};

// ----------------------------
// Ring buffer for TX audio (bytes)
// ----------------------------
// 8 kHz * 4 B/frame = 32 kB/s. A small buffer works well.
// We'll use 16 KB ring buffer to absorb USB jitter.
static const uint32_t RB_SIZE = 16 * 1024;
static uint8_t rb[RB_SIZE];
static volatile uint32_t rb_w = 0;
static volatile uint32_t rb_r = 0;

static inline uint32_t rb_count() {
  return (rb_w - rb_r) & (RB_SIZE - 1);
}
static inline uint32_t rb_free() {
  return (RB_SIZE - 1) - rb_count();
}

static void rb_reset() {
  rb_w = rb_r = 0;
}

// RB_SIZE must be power of two for mask to work
static_assert((RB_SIZE & (RB_SIZE - 1)) == 0, "RB_SIZE must be power of two");

static void rb_write_bytes(const uint8_t *data, uint32_t n) {
  // Drop data if buffer full (we track overruns)
  for (uint32_t i = 0; i < n; i++) {
    if (rb_free() == 0) return;
    rb[rb_w] = data[i];
    rb_w = (rb_w + 1) & (RB_SIZE - 1);
  }
}

static uint32_t rb_read_bytes(uint8_t *out, uint32_t n) {
  uint32_t got = 0;
  while (got < n && rb_count() > 0) {
    out[got++] = rb[rb_r];
    rb_r = (rb_r + 1) & (RB_SIZE - 1);
  }
  return got;
}

// Stats
static volatile uint32_t g_crc_fail = 0;
static volatile uint32_t g_seq_drop = 0;
static volatile uint32_t g_rb_overrun = 0;
static volatile uint32_t g_i2s_underrun = 0;

// ----------------------------
// CRC16-CCITT (0x1021, init 0xFFFF)
// Must match Python crc16_ccitt()
// ----------------------------
static uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) {
      if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
      else crc <<= 1;
    }
  }
  return crc;
}

// ----------------------------
// PLL/DDS helpers
// ----------------------------
static void setADFCE(int pin, bool enable) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, enable ? HIGH : LOW);
}

static void programADF(ADF4350 &pll, uint32_t freq_hz) {
  pll.initialize(freq_hz, PLL_REFERENCE_FREQ_MHZ);
  pll.setRfPower(2);
}

static void programDDS(float freq_hz) {
  if (!DDS) return;
  DDS->update_freq(freq_hz);
}

static bool readLock(int pin) {
  return digitalRead(pin) == HIGH;
}

// ----------------------------
// ASCII command handling (IDLE mode)
// ----------------------------
static String readLineNonBlocking() {
  static String line;
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      String out = line;
      line = "";
      out.trim();
      return out;
    }
    line += ch;
    if (line.length() > 200) { line = ""; return ""; }
  }
  return "";
}

static bool parseMHzValue(const String &cmd, const char *prefix, float &mhz_out) {
  if (!cmd.startsWith(prefix)) return false;
  int eq = cmd.indexOf('=');
  if (eq < 0) return false;
  String rhs = cmd.substring(eq + 1);
  rhs.trim();
  mhz_out = rhs.toFloat();
  return true;
}

static bool parseBoolValue(const String &cmd, const char *prefix, bool &b_out) {
  if (!cmd.startsWith(prefix)) return false;
  int eq = cmd.indexOf('=');
  if (eq < 0) return false;
  String rhs = cmd.substring(eq + 1);
  rhs.trim();
  if (rhs == "1" || rhs.equalsIgnoreCase("ON") || rhs.equalsIgnoreCase("TRUE")) { b_out = true; return true; }
  if (rhs == "0" || rhs.equalsIgnoreCase("OFF") || rhs.equalsIgnoreCase("FALSE")) { b_out = false; return true; }
  return false;
}

static void handleAsciiCommand(const String &cmd) {
  if (cmd.length() == 0) return;

  if (cmd == "MODE=TX") {
    g_mode = MODE_TX_STREAM;
    rb_reset();
    Serial.println("OK MODE=TX");
    return;
  }

  if (cmd == "MODE=IDLE") {
    g_mode = MODE_IDLE;
    rb_reset();
    Serial.println("OK MODE=IDLE");
    return;
  }

  if (cmd == "STATS?") {
    Serial.printf("STATS CRC_FAIL=%lu SEQ_DROP=%lu RB_OVERRUN=%lu I2S_UNDERRUN=%lu\n",
                  (unsigned long)g_crc_fail,
                  (unsigned long)g_seq_drop,
                  (unsigned long)g_rb_overrun,
                  (unsigned long)g_i2s_underrun);
    return;
  }

  float mhz;
  if (parseMHzValue(cmd, "ADF1=", mhz)) {
    uint32_t hz = (uint32_t)(mhz * 1e6f + 0.5f);
    programADF(ADF1, hz);
    Serial.printf("OK ADF1=%.3f MHz\n", hz / 1e6f);
    return;
  }
  if (parseMHzValue(cmd, "ADF2=", mhz)) {
    uint32_t hz = (uint32_t)(mhz * 1e6f + 0.5f);
    programADF(ADF2, hz);
    Serial.printf("OK ADF2=%.3f MHz\n", hz / 1e6f);
    return;
  }
  bool b;
  if (parseBoolValue(cmd, "ADF1CE=", b)) {
    setADFCE(ADF4350_1_CE_PIN, b);
    Serial.printf("OK ADF1CE=%d\n", (int)b);
    return;
  }
  if (parseBoolValue(cmd, "ADF2CE=", b)) {
    setADFCE(ADF4350_2_CE_PIN, b);
    Serial.printf("OK ADF2CE=%d\n", (int)b);
    return;
  }
  if (parseMHzValue(cmd, "AD9834=", mhz)) {
    programDDS(mhz * 1e6f);
    Serial.printf("OK AD9834=%.3f MHz\n", mhz);
    return;
  }
  if (cmd.startsWith("TRANSMIT=")) {
    String rhs = cmd.substring(9);
    rhs.trim();
    if (rhs == "ON") { digitalWrite(RF_RELAY_PIN, HIGH); Serial.println("OK TRANSMIT=ON"); return; }
    if (rhs == "OFF") { digitalWrite(RF_RELAY_PIN, LOW); Serial.println("OK TRANSMIT=OFF"); return; }
    Serial.println("ERR TRANSMIT expects ON/OFF");
    return;
  }

  if (cmd == "HELP" || cmd == "?") {
    Serial.println("Commands:");
    Serial.println("  MODE=TX | MODE=IDLE");
    Serial.println("  STATS?");
    Serial.println("  ADF1=<MHz>  ADF2=<MHz>");
    Serial.println("  ADF1CE=0/1  ADF2CE=0/1");
    Serial.println("  AD9834=<MHz>");
    Serial.println("  TRANSMIT=ON/OFF");
    return;
  }

  Serial.printf("ERR Unknown cmd: %s\n", cmd.c_str());
}

// ----------------------------
// TX stream packet parser
// - Looks for SYNC 0x55 0xAA
// - Reads header: TYPE, SEQ(2), LEN(2)
// - Reads payload LEN (expect 1024)
// - Reads CRC16 (optional)
// - Writes payload bytes into ring buffer
//
// Also includes a lightweight escape hatch to detect "MODE=IDLE\n"
// if it arrives after streaming stops.
// ----------------------------
static bool tryParseIdleLineInTxMode(uint8_t b) {
  // Very small ASCII detector for MODE=IDLE lines when streaming has stopped.
  static char line[32];
  static uint8_t idx = 0;

  if (b == '\r') return false;

  if (b == '\n') {
    line[idx] = 0;
    idx = 0;
    if (strcmp(line, "MODE=IDLE") == 0) {
      g_mode = MODE_IDLE;
      rb_reset();
      Serial.println("OK MODE=IDLE");
      return true;
    }
    return false;
  }

  if (idx < sizeof(line) - 1) {
    // Only accept printable-ish chars to reduce false triggers
    if (b >= 32 && b <= 126) {
      line[idx++] = (char)b;
    } else {
      idx = 0;
    }
  } else {
    idx = 0;
  }

  return false;
}

static void processTxStreamBytes() {
  // State machine for packet parsing
  enum PState { WAIT_SYNC0, WAIT_SYNC1, READ_HDR, READ_PAYLOAD, READ_CRC };
  static PState st = WAIT_SYNC0;

  static uint8_t hdr[6];  // TYPE + SEQ(2) + LEN(2) + (one spare for alignment) -> but we'll pack exactly 5 bytes; use 6 for simplicity
  static uint8_t hdr_i = 0;

  static uint8_t type = 0;
  static uint16_t seq = 0;
  static uint16_t len = 0;

  static uint8_t payload[PAYLOAD_BYTES]; // fixed max
  static uint16_t pay_i = 0;

  static uint8_t crc_bytes[2];
  static uint8_t crc_i = 0;

  while (Serial.available()) {
    uint8_t b = (uint8_t)Serial.read();

    // Escape hatch: if user stops streamer and sends MODE=IDLE, catch it.
    // Only try this if we are not currently inside a packet.
    if (st == WAIT_SYNC0 || st == WAIT_SYNC1) {
      if (tryParseIdleLineInTxMode(b)) {
        // switched to IDLE, stop parsing
        st = WAIT_SYNC0;
        return;
      }
    }

    switch (st) {
      case WAIT_SYNC0:
        if (b == SYNC0) st = WAIT_SYNC1;
        break;

      case WAIT_SYNC1:
        if (b == SYNC1) {
          st = READ_HDR;
          hdr_i = 0;
        } else {
          st = WAIT_SYNC0;
        }
        break;

      case READ_HDR:
        // Expect 1 (TYPE) + 2 (SEQ) + 2 (LEN) = 5 bytes
        hdr[hdr_i++] = b;
        if (hdr_i >= 5) {
          type = hdr[0];
          seq  = (uint16_t)hdr[1] | ((uint16_t)hdr[2] << 8);
          len  = (uint16_t)hdr[3] | ((uint16_t)hdr[4] << 8);

          // Validate quickly
          if (type != TYPE_TXAUDIO || len != PAYLOAD_BYTES) {
            // Not our stream packet; resync
            st = WAIT_SYNC0;
            break;
          }

          pay_i = 0;
          st = READ_PAYLOAD;
        }
        break;

      case READ_PAYLOAD:
        if (pay_i < PAYLOAD_BYTES) {
          payload[pay_i++] = b;
          if (pay_i >= PAYLOAD_BYTES) {
            if (USE_CRC16) {
              crc_i = 0;
              st = READ_CRC;
            } else {
              // accept without CRC
              if (rb_free() < PAYLOAD_BYTES) g_rb_overrun++;
              else rb_write_bytes(payload, PAYLOAD_BYTES);
              st = WAIT_SYNC0;
            }
          }
        } else {
          st = WAIT_SYNC0;
        }
        break;

      case READ_CRC:
        crc_bytes[crc_i++] = b;
        if (crc_i >= 2) {
          uint16_t rx_crc = (uint16_t)crc_bytes[0] | ((uint16_t)crc_bytes[1] << 8);

          // CRC computed over (TYPE..LEN..PAYLOAD) i.e. exclude SYNC
          // Data = hdr[0..4] + payload
          uint8_t crc_buf[5 + PAYLOAD_BYTES];
          memcpy(crc_buf, hdr, 5);
          memcpy(crc_buf + 5, payload, PAYLOAD_BYTES);
          uint16_t calc_crc = crc16_ccitt(crc_buf, sizeof(crc_buf));

          if (calc_crc != rx_crc) {
            g_crc_fail++;
            // drop packet
          } else {
            if (rb_free() < PAYLOAD_BYTES) {
              g_rb_overrun++;
            } else {
              rb_write_bytes(payload, PAYLOAD_BYTES);
            }
          }

          st = WAIT_SYNC0;
        }
        break;
    }
  }
}

// ----------------------------
// DAC pump: write I/Q frames to I2S at steady rate
// - In TX mode: drain ring buffer; if not enough, fill zeros
// - In IDLE: output zeros
// ----------------------------
static void pumpDac() {
  // We'll write in chunks matching payload size (1024 bytes) for efficiency.
  static uint8_t out_bytes[PAYLOAD_BYTES];

  uint32_t need = PAYLOAD_BYTES;

  if (g_mode == MODE_TX_STREAM) {
    uint32_t got = rb_read_bytes(out_bytes, need);
    if (got < need) {
      // underrun: pad with zeros
      memset(out_bytes + got, 0, need - got);
      g_i2s_underrun++;
    }
  } else {
    memset(out_bytes, 0, need);
  }

  size_t bytes_written = 0;
  i2s_write(I2S_PORT_DAC, out_bytes, need, &bytes_written, portMAX_DELAY);
}

// ----------------------------
// Setup / Loop
// ----------------------------
void setup() {
  Serial.begin(460800); // match your chosen BAUD_RATE
  delay(50);

  // Basic pin init / hardening
  pinMode(RF_RELAY_PIN, OUTPUT);
  digitalWrite(RF_RELAY_PIN, LOW);

  pinMode(ADF4350_1_LD_PIN, INPUT);
  pinMode(ADF4350_2_LD_PIN, INPUT);

  // SPI: disable automatic SS to avoid any SS weirdness. (GPIO5 no longer used, but keep good hygiene.)
  SPI.begin(18, 19, 23, -1);

  // Enable PLLs
  setADFCE(ADF4350_1_CE_PIN, true);
  setADFCE(ADF4350_2_CE_PIN, true);

  // Program defaults
  programADF(ADF1, 988000000);
  programADF(ADF2, 1000000000);

  DDS = new AD9834(AD9834_FSYNC_PIN);
  programDDS(26000000.0f);

  // I2S DAC init
  i2s_driver_install(I2S_PORT_DAC, &i2s_dac_config, 0, NULL);
  i2s_set_pin(I2S_PORT_DAC, &i2s_dac_pins);
  i2s_zero_dma_buffer(I2S_PORT_DAC);

  rb_reset();

  Serial.println("ESP32 ready. Use MODE=TX then stream TXAUDIO packets (8kHz I/Q).");
  Serial.println("Type HELP for commands (in IDLE).");
}

void loop() {
  // Periodic lock reporting (safe even during TX streaming)
  static uint32_t last_ms = 0;
  uint32_t now = millis();
  if (now - last_ms >= 500) {
    last_ms = now;
    Serial.printf("ADF4350_1_LOCKED=%d\n", readLock(ADF4350_1_LD_PIN) ? 1 : 0);
    Serial.printf("ADF4350_2_LOCKED=%d\n", readLock(ADF4350_2_LD_PIN) ? 1 : 0);
  }

  // Handle input depending on mode
  if (g_mode == MODE_IDLE) {
    String cmd = readLineNonBlocking();
    if (cmd.length()) handleAsciiCommand(cmd);
  } else {
    // MODE_TX_STREAM: parse binary stream (and allow MODE=IDLE escape line)
    processTxStreamBytes();
  }

  // Always keep DAC fed
  pumpDac();
}
    