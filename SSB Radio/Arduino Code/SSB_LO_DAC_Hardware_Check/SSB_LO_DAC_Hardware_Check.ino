#include <SPI.h>
#include <ADF4350.h>
#include <AD9834.h>
#include <driver/i2s.h>
#include <math.h>

// ----------------------------
// Constants / Config
// ----------------------------
#define PLL_REFERENCE_FREQ_MHZ     10     // MHz reference for ADF4350
#define AD9834_REFERENCE_FREQ_MHZ  75     // MHz reference for AD9834 (library-dependent)

#define SAMPLE_RATE   48000
#define SAMPLE_BITS   16
#define BUFFER_SIZE   1024          // int16 samples, interleaved LR

// Test tone
static const float TONE_FREQ_HZ = 2000.0f; // 2 kHz I/Q test tone
static const float TWO_PI = 6.2831853071795864769f;

// ----------------------------
// Pin Definitions
// ----------------------------
// ADF4350 #1
#define ADF4350_1_LE_PIN 21
#define ADF4350_1_CE_PIN 16
#define ADF4350_1_LD_PIN 34  // input-only, no internal pulls on 34..39

// ADF4350 #2
#define ADF4350_2_LE_PIN 13
#define ADF4350_2_CE_PIN 17
#define ADF4350_2_LD_PIN 35  // input-only, no internal pulls on 34..39

// AD9834
#define AD9834_FSYNC_PIN 15

// I2S ADC pins (RX)
#define I2S_ADC_BCLK 14
#define I2S_ADC_WCLK 27
#define I2S_ADC_DIN  32

// I2S DAC pins (TX)
#define I2S_DAC_BCLK 26
#define I2S_DAC_WCLK 25
#define I2S_DAC_DOUT 22

// RF Relay
#define RF_RELAY_PIN 33

// ----------------------------
// Devices
// ----------------------------
ADF4350 ADF1(ADF4350_1_LE_PIN);
ADF4350 ADF2(ADF4350_2_LE_PIN);
AD9834 *DDS = nullptr;

// ----------------------------
// State
// ----------------------------
static uint32_t adf1_freq_hz = 988000000;
static uint32_t adf2_freq_hz = 1000000000;
static float    dds_freq_hz  = 26000000.0f;

static bool tone_iq_enabled = false;

// Audio buffers
static int16_t adc_buffer[BUFFER_SIZE];
static int16_t dac_buffer[BUFFER_SIZE];

// Phase accumulator for I/Q tone
static float phase = 0.0f;

// ----------------------------
// I2S Config
// ----------------------------
i2s_config_t i2s_adc_config = {
  .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
  .sample_rate = SAMPLE_RATE,
  .bits_per_sample = (i2s_bits_per_sample_t)SAMPLE_BITS,
  .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
  .communication_format = I2S_COMM_FORMAT_STAND_I2S,
  .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
  .dma_buf_count = 8,
  .dma_buf_len = BUFFER_SIZE,
  .use_apll = true,
  .tx_desc_auto_clear = false,
  .fixed_mclk = 0
};

i2s_config_t i2s_dac_config = {
  .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
  .sample_rate = SAMPLE_RATE,
  .bits_per_sample = (i2s_bits_per_sample_t)SAMPLE_BITS,
  .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
  .communication_format = I2S_COMM_FORMAT_STAND_I2S,
  .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
  .dma_buf_count = 8,
  .dma_buf_len = BUFFER_SIZE,
  .use_apll = true,
  .tx_desc_auto_clear = true,
  .fixed_mclk = 0
};

i2s_pin_config_t i2s_adc_pins = {
  .bck_io_num = I2S_ADC_BCLK,
  .ws_io_num = I2S_ADC_WCLK,
  .data_out_num = I2S_PIN_NO_CHANGE,
  .data_in_num = I2S_ADC_DIN
};

i2s_pin_config_t i2s_dac_pins = {
  .bck_io_num = I2S_DAC_BCLK,
  .ws_io_num = I2S_DAC_WCLK,
  .data_out_num = I2S_DAC_DOUT,
  .data_in_num = I2S_PIN_NO_CHANGE
};

// ----------------------------
// Helpers
// ----------------------------
static void setADFCE(int ce_pin, bool enable) {
  pinMode(ce_pin, OUTPUT);
  digitalWrite(ce_pin, enable ? HIGH : LOW);
}

static void initLockDetectPin(int ld_pin) {
  pinMode(ld_pin, INPUT);  // external pullup/pulldown recommended if floating
}

static bool readLock(int ld_pin) {
  return digitalRead(ld_pin) == HIGH;
}

static void programADF(ADF4350 &pll, uint32_t frequency_hz) {
  // Library uses MHz reference; you used PLL.initialize(frequency, PLL_REFERENCE_FREQ)
  pll.initialize(frequency_hz, PLL_REFERENCE_FREQ_MHZ);
  pll.setRfPower(2);
}

static void programDDS(float freq_hz) {
  if (!DDS) return;
  DDS->update_freq(freq_hz);
}

// Generate 2 kHz I/Q tone into dac_buffer (stereo LR)
static void fillIQToneBuffer(int16_t *buf, int samples_interleaved) {
  // samples_interleaved is count of int16 values (LRLR...), must be even
  const float phase_inc = TWO_PI * (TONE_FREQ_HZ / (float)SAMPLE_RATE);

  for (int i = 0; i < samples_interleaved; i += 2) {
    float s = sinf(phase);        // I
    float c = cosf(phase);        // Q (90° lead)
    int16_t I = (int16_t)(s * 32767.0f);
    int16_t Q = (int16_t)(c * 32767.0f);

    buf[i]     = I;  // Left
    buf[i + 1] = Q;  // Right

    phase += phase_inc;
    if (phase >= TWO_PI) phase -= TWO_PI;
  }
}

static void fillZeros(int16_t *buf, int samples_interleaved) {
  for (int i = 0; i < samples_interleaved; i++) buf[i] = 0;
}

// ----------------------------
// Command parsing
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
    // prevent runaway
    if (line.length() > 200) {
      line = "";
      return "";
    }
  }
  return "";
}

static bool startsWith(const String &s, const char *prefix) {
  return s.startsWith(prefix);
}

// Parse "X=Y" where Y is float MHz
static bool parseMHzValue(const String &cmd, const char *prefix, float &mhz_out) {
  if (!cmd.startsWith(prefix)) return false;
  int eq = cmd.indexOf('=');
  if (eq < 0) return false;
  String rhs = cmd.substring(eq + 1);
  rhs.trim();
  mhz_out = rhs.toFloat();
  return true;
}

// Parse "X=0/1"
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

static void handleCommand(const String &cmd) {
  if (cmd.length() == 0) return;

  // ADF1=xxx.xxx (MHz)
  float mhz;
  if (parseMHzValue(cmd, "ADF1=", mhz)) {
    uint32_t hz = (uint32_t)(mhz * 1e6f + 0.5f);
    adf1_freq_hz = hz;
    programADF(ADF1, adf1_freq_hz);
    Serial.printf("OK ADF1=%.3f MHz\n", adf1_freq_hz / 1e6);
    return;
  }

  // ADF2=xxx.xxx (MHz)
  if (parseMHzValue(cmd, "ADF2=", mhz)) {
    uint32_t hz = (uint32_t)(mhz * 1e6f + 0.5f);
    adf2_freq_hz = hz;
    programADF(ADF2, adf2_freq_hz);
    Serial.printf("OK ADF2=%.3f MHz\n", adf2_freq_hz / 1e6);
    return;
  }

  // ADF1CE=0/1
  bool b;
  if (parseBoolValue(cmd, "ADF1CE=", b)) {
    setADFCE(ADF4350_1_CE_PIN, b);
    Serial.printf("OK ADF1CE=%d\n", (int)b);
    return;
  }

  // ADF2CE=0/1
  if (parseBoolValue(cmd, "ADF2CE=", b)) {
    setADFCE(ADF4350_2_CE_PIN, b);
    Serial.printf("OK ADF2CE=%d\n", (int)b);
    return;
  }

  // AD9834=xxx.xxx (MHz)
  if (parseMHzValue(cmd, "AD9834=", mhz)) {
    float hz = mhz * 1e6f;
    dds_freq_hz = hz;
    programDDS(dds_freq_hz);
    Serial.printf("OK AD9834=%.3f MHz\n", dds_freq_hz / 1e6);
    return;
  }

  // TONEIQ=ON/OFF or 1/0
  if (parseBoolValue(cmd, "TONEIQ=", b)) {
    tone_iq_enabled = b;
    Serial.printf("OK TONEIQ=%d\n", (int)tone_iq_enabled);
    return;
  }

  // TRANSMIT=ON/OFF
  if (cmd.startsWith("TRANSMIT=")) {
    String rhs = cmd.substring(9);
    rhs.trim();
    if (rhs == "ON") {
      digitalWrite(RF_RELAY_PIN, HIGH);
      Serial.println("OK TRANSMIT=ON");
    } else if (rhs == "OFF") {
      digitalWrite(RF_RELAY_PIN, LOW);
      Serial.println("OK TRANSMIT=OFF");
    } else {
      Serial.println("ERR TRANSMIT expects ON/OFF");
    }
    return;
  }

  // Help
  if (cmd == "HELP" || cmd == "?") {
    Serial.println("Commands:");
    Serial.println("  ADF1=<MHz>       (e.g., ADF1=988.000)");
    Serial.println("  ADF2=<MHz>");
    Serial.println("  ADF1CE=0/1");
    Serial.println("  ADF2CE=0/1");
    Serial.println("  AD9834=<MHz>");
    Serial.println("  TONEIQ=ON/OFF");
    Serial.println("  TRANSMIT=ON/OFF");
    return;
  }

  Serial.printf("ERR Unknown command: %s\n", cmd.c_str());
}

// ----------------------------
// Setup / Loop
// ----------------------------
void setup() {
  Serial.begin(115200);

  // IMPORTANT: avoid default SS (GPIO5) being toggled by SPI driver
  // Adjust pins if you wired SPI differently.
  // Typical VSPI pins: SCK=18, MISO=19, MOSI=23
  SPI.begin(18, 19, 23, -1);

  // CE pins
  setADFCE(ADF4350_1_CE_PIN, true);
  setADFCE(ADF4350_2_CE_PIN, true);

  // LD pins
  initLockDetectPin(ADF4350_1_LD_PIN);
  initLockDetectPin(ADF4350_2_LD_PIN);

  // Program PLLs
  programADF(ADF1, adf1_freq_hz);
  programADF(ADF2, adf2_freq_hz);

  // DDS
  DDS = new AD9834(AD9834_FSYNC_PIN);
  // If your AD9834 library needs explicit ref clock config, we’ll add it.
  programDDS(dds_freq_hz);

  // I2S install
  i2s_driver_install(I2S_NUM_1, &i2s_adc_config, 0, NULL);
  i2s_set_pin(I2S_NUM_1, &i2s_adc_pins);

  i2s_driver_install(I2S_NUM_0, &i2s_dac_config, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &i2s_dac_pins);

  // Relay
  pinMode(RF_RELAY_PIN, OUTPUT);
  digitalWrite(RF_RELAY_PIN, LOW);

  Serial.println("Initialization complete.");
  Serial.println("Type HELP for commands.");
}

void loop() {
  // Handle serial commands
  String cmd = readLineNonBlocking();
  if (cmd.length()) handleCommand(cmd);

  // Periodic lock reporting (500 ms)
  static uint32_t last_ms = 0;
  uint32_t now = millis();
  if (now - last_ms >= 500) {
    last_ms = now;
    Serial.printf("ADF4350_1_LOCKED=%d\n", readLock(ADF4350_1_LD_PIN) ? 1 : 0);
    Serial.printf("ADF4350_2_LOCKED=%d\n", readLock(ADF4350_2_LD_PIN) ? 1 : 0);
  }

  // Read ADC (we don't print samples; just keep pipeline alive)
  size_t bytes_read = 0;
  esp_err_t r = i2s_read(I2S_NUM_1, adc_buffer, sizeof(adc_buffer), &bytes_read, 0);
  (void)r;
  // If you want, we can add a lightweight RMS meter here later.

  // Generate DAC output
  if (tone_iq_enabled) {
    fillIQToneBuffer(dac_buffer, BUFFER_SIZE);
  } else {
    // For hardware testing, silence when tone is off.
    // (If you want "ADC passthrough" mode later, we can implement it.)
    fillZeros(dac_buffer, BUFFER_SIZE);
  }

  size_t bytes_written = 0;
  i2s_write(I2S_NUM_0, dac_buffer, sizeof(dac_buffer), &bytes_written, portMAX_DELAY);
}
