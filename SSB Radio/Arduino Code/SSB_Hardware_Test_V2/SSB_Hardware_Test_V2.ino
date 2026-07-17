#include <SPI.h>
#include <ADF4350.h>
#include <AD9834.h>

#include <driver/i2s.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// Pinout

// ADF4350 #1
#define ADF4350_1_LE_PIN 21   
#define ADF4350_1_CE_PIN 16
#define ADF4350_1_LD_PIN 34   

// ADF4350 #2
#define ADF4350_2_LE_PIN 13
#define ADF4350_2_CE_PIN 17
#define ADF4350_2_LD_PIN 35   

// AD9834
#define AD9834_FSYNC_PIN 15

// I2S DAC (PCM5102)
#define I2S_DAC_BCLK 26
#define I2S_DAC_WCLK 25
#define I2S_DAC_DOUT 22

// Relays
#define RF_RELAY_PIN 33   // HIGH=TX, LOW=RX
#define PA_RELAY_PIN  4   // HIGH=PA ON, LOW=PA OFF (active-high relay board)

// Audio format (locked)
#define SAMPLE_RATE   8000
#define SAMPLE_BITS   16

// UART
#define BAUD_RATE 115200

// LO constants
#define PLL_REFERENCE_FREQ_MHZ 10
#define DDS_REFERENCE_FREQ_MHZ 75 

// I2S
static const i2s_port_t I2S_PORT_DAC = I2S_NUM_0;

static i2s_config_t i2s_dac_config = {
  .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
  .sample_rate = SAMPLE_RATE,
  .bits_per_sample = (i2s_bits_per_sample_t)SAMPLE_BITS,
  .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,      // stereo I/Q
  .communication_format = I2S_COMM_FORMAT_STAND_I2S,
  .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
  .dma_buf_count = 8,
  .dma_buf_len = 256,                                // frames per DMA buffer (tweakable)
  .use_apll = true,
  .tx_desc_auto_clear = true,
  .fixed_mclk = 0
};

static i2s_pin_config_t i2s_dac_pins = {
  .bck_io_num = I2S_DAC_BCLK,
  .ws_io_num = I2S_DAC_WCLK,
  .data_out_num = I2S_DAC_DOUT,
  .data_in_num = I2S_PIN_NO_CHANGE
};

// Devices
ADF4350 ADF1(ADF4350_1_LE_PIN);
ADF4350 ADF2(ADF4350_2_LE_PIN);

AD9834 *DDS = nullptr;

// State
static volatile bool g_tx_enabled = false;
static volatile bool g_dac_streaming = false;

// Relay sequencing
static void setTx(bool on) {
  if (on == g_tx_enabled) return;
  g_tx_enabled = on;

  if (on) {
    // TX enable sequence: RF->TX then PA->ON
    digitalWrite(RF_RELAY_PIN, HIGH);
    delay(30);
    digitalWrite(PA_RELAY_PIN, HIGH);
    delay(150);
  } else {
    // TX disable sequence: PA->OFF then RF->RX
    digitalWrite(PA_RELAY_PIN, LOW);
    delay(150);
    digitalWrite(RF_RELAY_PIN, LOW);
    delay(30);
  }
}

// ADF init helper
static void initializeADF(ADF4350 &pll, uint32_t freq_hz, int ce_pin, int ld_pin, const char *name) {
  pinMode(ce_pin, OUTPUT);
  digitalWrite(ce_pin, HIGH);

  pinMode(ld_pin, INPUT);

  pll.initialize(freq_hz, PLL_REFERENCE_FREQ_MHZ);
  pll.setRfPower(2);

  bool locked = digitalRead(ld_pin);
  Serial.printf("%s set to %.3f MHz | LOCK=%d\n", name, freq_hz / 1e6, locked ? 1 : 0);
}

// DAC stream ring buffer
// Store raw little-endian int16 stereo frames (I,Q) = 4 bytes per frame
static const size_t RB_SIZE = 16384; // bytes; must be power of two
static uint8_t rb[RB_SIZE];
static volatile size_t rb_w = 0;
static volatile size_t rb_r = 0;

static inline size_t rb_available() {
  return (rb_w - rb_r) & (RB_SIZE - 1);
}

static inline size_t rb_free() {
  return (RB_SIZE - 1) - rb_available();
}

static void rb_write_bytes(const uint8_t *src, size_t n) {
  // Caller must ensure enough free space
  for (size_t i = 0; i < n; i++) {
    rb[rb_w] = src[i];
    rb_w = (rb_w + 1) & (RB_SIZE - 1);
  }
}

static size_t rb_read_bytes(uint8_t *dst, size_t n) {
  size_t avail = rb_available();
  if (n > avail) n = avail;

  for (size_t i = 0; i < n; i++) {
    dst[i] = rb[rb_r];
    rb_r = (rb_r + 1) & (RB_SIZE - 1);
  }
  return n;
}

// Binary audio packet parsing
static bool read_exact(uint8_t *buf, size_t n, uint32_t timeout_ms) {
  uint32_t start = millis();
  size_t got = 0;
  while (got < n) {
    if ((millis() - start) > timeout_ms) return false;
    int c = Serial.read();
    if (c < 0) {
      delay(1);
      continue;
    }
    buf[got++] = (uint8_t)c;
  }
  return true;
}

static void ingest_audio_packets() {
  // Looks for "IQ16" header, then reads nframes and payload.
  while (Serial.available() >= 4) {
    // Peek 4 bytes without consuming too aggressively:
    uint8_t hdr[4];
    if (!read_exact(hdr, 4, 10)) return;

    if (!(hdr[0] == 'I' && hdr[1] == 'Q' && hdr[2] == '1' && hdr[3] == '6')) {
      continue;
    }

    uint8_t nf_le[2];
    if (!read_exact(nf_le, 2, 10)) return;
    uint16_t nframes = (uint16_t)nf_le[0] | ((uint16_t)nf_le[1] << 8);

    // Payload bytes: nframes * 4 (I16,Q16)
    size_t payload = (size_t)nframes * 4;
    if (payload == 0) return;

    // If ring buffer can’t accept, drop packet (test code)
    if (rb_free() < payload) {
      // Consume and discard to keep stream aligned
      while (payload--) {
        while (!Serial.available()) delay(1);
        (void)Serial.read();
      }
      return;
    }

    // Read payload in chunks
    uint8_t tmp[256];
    size_t remaining = payload;
    while (remaining) {
      size_t chunk = remaining > sizeof(tmp) ? sizeof(tmp) : remaining;
      if (!read_exact(tmp, chunk, 50)) return;
      rb_write_bytes(tmp, chunk);
      remaining -= chunk;
    }
  }
}

// I2S pump task
static void pumpDacTask(void *arg) {
  uint8_t out_bytes[512]; // multiple of 4
  while (true) {
    if (g_dac_streaming) {
      // keep ingesting serial packets in the background
      ingest_audio_packets();

      // feed I2S from ring buffer; if underflow, output zeros
      size_t need = sizeof(out_bytes);
      size_t got = rb_read_bytes(out_bytes, need);

      if (got < need) {
        // zero-fill remainder
        memset(out_bytes + got, 0, need - got);
      }

      size_t bytes_written = 0;
      i2s_write(I2S_PORT_DAC, out_bytes, need, &bytes_written, portMAX_DELAY);
    } else {
      // Not streaming: keep DAC quiet
      uint8_t zeros[256];
      memset(zeros, 0, sizeof(zeros));
      size_t bytes_written = 0;
      i2s_write(I2S_PORT_DAC, zeros, sizeof(zeros), &bytes_written, portMAX_DELAY);
      delay(10);
    }
  }
}

// Command handling (text)
static void handle_command(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "TRANSMIT=ON") {
    setTx(true);
    Serial.println("OK TRANSMIT=ON");
    return;
  }
  if (cmd == "TRANSMIT=OFF") {
    setTx(false);
    Serial.println("OK TRANSMIT=OFF");
    return;
  }

  if (cmd == "DAC=START") {
    rb_w = rb_r = 0;
    g_dac_streaming = true;
    Serial.println("OK DAC=START");
    return;
  }
  if (cmd == "DAC=STOP") {
    g_dac_streaming = false;
    rb_w = rb_r = 0;
    Serial.println("OK DAC=STOP");
    return;
  }

  if (cmd.startsWith("LO1=")) {
    uint32_t f = (uint32_t)cmd.substring(4).toInt();
    initializeADF(ADF1, f, ADF4350_1_CE_PIN, ADF4350_1_LD_PIN, "ADF1");
    Serial.println("OK LO1");
    return;
  }
  if (cmd.startsWith("LO2=")) {
    uint32_t f = (uint32_t)cmd.substring(4).toInt();
    initializeADF(ADF2, f, ADF4350_2_CE_PIN, ADF4350_2_LD_PIN, "ADF2");
    Serial.println("OK LO2");
    return;
  }

  if (cmd.startsWith("DDS=")) {
    uint32_t f = (uint32_t)cmd.substring(4).toInt();
    if (DDS) {
      DDS->update_freq((float)f);
      Serial.printf("OK DDS %.3f MHz\n", f / 1e6);
    } else {
      Serial.println("ERR DDS not init");
    }
    return;
  }

  if (cmd == "STATUS") {
    Serial.printf("TX=%d PA=%d DAC=%d RB_AVAIL=%u\n",
                  g_tx_enabled ? 1 : 0,
                  digitalRead(PA_RELAY_PIN) ? 1 : 0,
                  g_dac_streaming ? 1 : 0,
                  (unsigned)rb_available());
    Serial.printf("LOCK1=%d LOCK2=%d\n",
                  digitalRead(ADF4350_1_LD_PIN) ? 1 : 0,
                  digitalRead(ADF4350_2_LD_PIN) ? 1 : 0);
    return;
  }

  Serial.println("ERR UNKNOWN_CMD");
}

// Setup / loop
void setup() {
  Serial.begin(BAUD_RATE);

  pinMode(RF_RELAY_PIN, OUTPUT);
  pinMode(PA_RELAY_PIN, OUTPUT);
  digitalWrite(RF_RELAY_PIN, LOW);   // RX default
  digitalWrite(PA_RELAY_PIN, LOW);   // PA off default

  SPI.begin(); // uses ESP32 default VSPI pins unless you override

  // DDS
  DDS = new AD9834(AD9834_FSYNC_PIN);

  // I2S DAC
  i2s_driver_install(I2S_PORT_DAC, &i2s_dac_config, 0, NULL);
  i2s_set_pin(I2S_PORT_DAC, &i2s_dac_pins);
  i2s_zero_dma_buffer(I2S_PORT_DAC);

  // Start DAC pump task
  xTaskCreatePinnedToCore(pumpDacTask, "pumpDac", 4096, NULL, 2, NULL, 1);

  Serial.println("READY");
  Serial.println("Commands: TRANSMIT=ON/OFF | DAC=START/STOP | LO1=<Hz> | LO2=<Hz> | DDS=<Hz> | STATUS");
}

void loop() {

  if (Serial.available()) {
    // If a binary stream is running, best to send commands between packets.
    if (Serial.peek() != 'I') {
      String cmd = Serial.readStringUntil('\n');
      handle_command(cmd);
    } else {
      delay(1);
    }
  } else {
    delay(2);
  }
}
