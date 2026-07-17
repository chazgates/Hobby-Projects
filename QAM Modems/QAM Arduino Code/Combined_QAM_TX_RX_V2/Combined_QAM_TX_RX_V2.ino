#include <Arduino.h>
#include <SPI.h>
#include <ADF4350.h>
#include <MCP492X.h>

// 
// Hardware pinout 
// 
// SPI and DAC settings
#define SCK_PIN 18
#define MOSI_PIN 23
#define DAC_CS_PIN 5
#define DAC_LDAC_PIN 21

// ADF4350 settings
#define ADF4350_1_LE_PIN 22
#define ADF4350_1_CE_PIN 25
#define ADF4350_1_LD_PIN 32
#define ADF4350_2_LE_PIN 26
#define ADF4350_2_CE_PIN 33
#define ADF4350_2_LD_PIN 14

// ADF4350 Reference Frequency
#define PLL_REFERENCE_FREQ 25 // MHz

ADF4350 adf4350_1(ADF4350_1_LE_PIN);
ADF4350 adf4350_2(ADF4350_2_LE_PIN);

MCP492X myDac(DAC_CS_PIN);

// 
// Modem settings
// 
static const uint32_t USB_BAUD = 115200;

static const uint32_t SYMBOL_PERIOD_US = 2000; // 2ms/symbol = 500 sym/s

// DAC sample settings 
static const int sampleRate = 40000;         // 40 kHz sample rate
static const int sineWaveSamples = 256;      // samples per cycle
static const int DAC_MID = 2048;             // midscale for 12-bit DAC
static const int DAC_MAX = 4095;

// QAM levels
static const int8_t qamLevels[4] = {-3, -1, 1, 3};

// Payload limit
static const uint16_t MAX_PAYLOAD = 256;

// Framing
static const uint8_t PREAMBLE_SYMBOL = 0xA;
static const uint16_t PREAMBLE_LEN_SYMS = 64;
static const uint8_t SYNC_PATTERN[] = { 0x0, 0xF, 0x0, 0xF, 0x9, 0x6 };
static const uint8_t SYNC_LEN = sizeof(SYNC_PATTERN);

// 
// Constellation index convention
// Index = (I_index<<2) | Q_index, where indices 0..3 map to [-3,-1,+1,+3]
// 
static inline int8_t idxToLevel(uint8_t idx01) { return qamLevels[idx01 & 3]; }

// These are the *current* I/Q symbol levels (−3,−1,+1,+3) chosen at symbol clock boundaries.
static volatile int8_t currentILevel = 0;
static volatile int8_t currentQLevel = 0;

// Scale factor: converts constellation level (±1,±3) into DAC amplitude.
// Tune this. Start conservative.
static const float TX_AMP_SCALE = 550.0f; // 3*550 = 1650 peak => fits in 0..4095 with margin

// 
// Sine tables (unit amplitude)
// 
static float sineWaveA[sineWaveSamples];
static float sineWaveB[sineWaveSamples];

// DAC timing
static uint32_t prevSampleMicros = 0;

// 
// CRC16-CCITT (0x1021), init 0xFFFF
// 
static uint16_t crc16_ccitt(const uint8_t *data, size_t len, uint16_t crc = 0xFFFF) {
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
  }
  return crc;
}

// 
// Hamming (7,4) encode/decode
// positions: 1:p1 2:p2 3:d1 4:p4 5:d2 6:d3 7:d4  (even parity)
// 
static uint8_t h74_encode_nibble(uint8_t nib) {
  uint8_t d1 = (nib >> 3) & 1;
  uint8_t d2 = (nib >> 2) & 1;
  uint8_t d3 = (nib >> 1) & 1;
  uint8_t d4 = (nib >> 0) & 1;

  uint8_t p1 = d1 ^ d2 ^ d4;
  uint8_t p2 = d1 ^ d3 ^ d4;
  uint8_t p4 = d2 ^ d3 ^ d4;

  uint8_t code = 0;
  code |= (p1 << 6);
  code |= (p2 << 5);
  code |= (d1 << 4);
  code |= (p4 << 3);
  code |= (d2 << 2);
  code |= (d3 << 1);
  code |= (d4 << 0);
  return code; // 7 bits used (bits 6..0)
}

static bool h74_decode_code(uint8_t code7, uint8_t &outNibble, bool &corrected) {
  uint8_t b1 = (code7 >> 6) & 1; // p1
  uint8_t b2 = (code7 >> 5) & 1; // p2
  uint8_t b3 = (code7 >> 4) & 1; // d1
  uint8_t b4 = (code7 >> 3) & 1; // p4
  uint8_t b5 = (code7 >> 2) & 1; // d2
  uint8_t b6 = (code7 >> 1) & 1; // d3
  uint8_t b7 = (code7 >> 0) & 1; // d4

  uint8_t s1 = b1 ^ b3 ^ b5 ^ b7;
  uint8_t s2 = b2 ^ b3 ^ b6 ^ b7;
  uint8_t s4 = b4 ^ b5 ^ b6 ^ b7;
  uint8_t syndrome = (s4 << 2) | (s2 << 1) | (s1 << 0); // 0..7

  corrected = false;
  if (syndrome != 0) {
    corrected = true;
    uint8_t pos = syndrome;         // 1..7
    uint8_t bitIndex = 7 - pos;     // pos1->bit6 ... pos7->bit0
    code7 ^= (1u << bitIndex);

    // re-check syndrome to detect uncorrectable
    b1 = (code7 >> 6) & 1;
    b2 = (code7 >> 5) & 1;
    b3 = (code7 >> 4) & 1;
    b4 = (code7 >> 3) & 1;
    b5 = (code7 >> 2) & 1;
    b6 = (code7 >> 1) & 1;
    b7 = (code7 >> 0) & 1;

    s1 = b1 ^ b3 ^ b5 ^ b7;
    s2 = b2 ^ b3 ^ b6 ^ b7;
    s4 = b4 ^ b5 ^ b6 ^ b7;
    if (((s4 << 2) | (s2 << 1) | s1) != 0) return false;
  }

  outNibble = (b3 << 3) | (b5 << 2) | (b6 << 1) | (b7 << 0);
  return true;
}

// 
// Gray mapping (per axis)
// Each symbol carries 4 coded bits: [Ibits(2)][Qbits(2)] in *binary*.
// Gray-code each 2-bit axis before converting to constellation index.
// 
static inline uint8_t bin2_to_gray2(uint8_t b) { return (b ^ (b >> 1)) & 0x3; }

static inline uint8_t gray2_to_bin2(uint8_t g) {
  // For 2-bit Gray: b1=g1, b0=g1 XOR g0
  uint8_t g1 = (g >> 1) & 1;
  uint8_t g0 = (g >> 0) & 1;
  uint8_t b1 = g1;
  uint8_t b0 = g1 ^ g0;
  return (b1 << 1) | b0;
}

static inline uint8_t nibble_to_symbol_gray16(uint8_t nib) {
  uint8_t i_bin  = (nib >> 2) & 0x3;
  uint8_t q_bin  = (nib >> 0) & 0x3;
  uint8_t i_gray = bin2_to_gray2(i_bin);
  uint8_t q_gray = bin2_to_gray2(q_bin);
  return (i_gray << 2) | q_gray; // (Iindex<<2)|(Qindex)
}

static inline uint8_t symbol_gray16_to_nibble(uint8_t sym) {
  uint8_t i_gray = (sym >> 2) & 0x3;
  uint8_t q_gray = (sym >> 0) & 0x3;
  uint8_t i_bin  = gray2_to_bin2(i_gray);
  uint8_t q_bin  = gray2_to_bin2(q_gray);
  return (i_bin << 2) | q_bin;
}

// 
// Bit pack/unpack (LSB-first)
// 
struct BitWriter {
  uint8_t *buf; size_t cap;
  size_t bytePos; uint8_t bitPos;
  BitWriter(uint8_t *b, size_t c): buf(b), cap(c), bytePos(0), bitPos(0) { memset(buf,0,cap); }
  bool writeBit(uint8_t bit){
    if(bytePos>=cap) return false;
    if(bit) buf[bytePos] |= (1u<<bitPos);
    if(++bitPos==8){ bitPos=0; bytePos++; }
    return true;
  }
  bool writeBits(uint32_t bits, uint8_t n){
    for(uint8_t i=0;i<n;i++) if(!writeBit((bits>>i)&1u)) return false;
    return true;
  }
  size_t bitsUsed() const { return bytePos*8 + bitPos; }
  size_t bytesUsed() const { return bytePos + (bitPos?1:0); }
};

struct BitReader {
  const uint8_t *buf; size_t len;
  size_t bytePos; uint8_t bitPos;
  BitReader(const uint8_t *b, size_t l): buf(b), len(l), bytePos(0), bitPos(0) {}
  bool readBit(uint8_t &bit){
    if(bytePos>=len) return false;
    bit = (buf[bytePos] >> bitPos) & 1u;
    if(++bitPos==8){ bitPos=0; bytePos++; }
    return true;
  }
  bool readBits(uint32_t &bits, uint8_t n){
    bits=0;
    for(uint8_t i=0;i<n;i++){
      uint8_t b;
      if(!readBit(b)) return false;
      bits |= (uint32_t)b << i;
    }
    return true;
  }
};

// 
// TX state machine (non-blocking)
// 
// Worst-case sizing with MAX_PAYLOAD=256:
// frameBytes = len+3 <= 259
// codedBits  = frameBytes * 14 <= 3626 bits
// symbols    = ceil(3626/4) <= 907 symbols
// total TX burst adds preamble+sync too.
static uint8_t txSymbols[PREAMBLE_LEN_SYMS + SYNC_LEN + 1000];
static size_t txSymLen = 0;
static volatile bool txActive = false;
static size_t txSymPos = 0;
static uint32_t lastSymMicros = 0;

// Prepare a full RF burst into txSymbols[]
static void build_tx_burst(const uint8_t *payload, uint8_t len) {
  // Build uncoded frame bytes: [LEN][PAYLOAD...][CRC16]
  static uint8_t frame[1 + MAX_PAYLOAD + 2];
  frame[0] = len;
  memcpy(&frame[1], payload, len);
  uint16_t crc = crc16_ccitt(frame, (size_t)len + 1, 0xFFFF);
  frame[1 + len] = (crc >> 8) & 0xFF;
  frame[2 + len] = (crc >> 0) & 0xFF;
  const size_t frameBytes = (size_t)len + 3;

  // FEC bitstream buffer: ceil(frameBytes*14/8) <= 454 bytes. Use 600 to be safe.
  static uint8_t codedBitBuf[600];
  BitWriter bw(codedBitBuf, sizeof(codedBitBuf));

  // Encode each nibble -> 7 bits, write to bitstream
  for (size_t i = 0; i < frameBytes; i++) {
    uint8_t b = frame[i];
    uint8_t hi = (b >> 4) & 0xF;
    uint8_t lo = (b >> 0) & 0xF;
    uint8_t cHi = h74_encode_nibble(hi);
    uint8_t cLo = h74_encode_nibble(lo);
    bw.writeBits(cHi, 7);
    bw.writeBits(cLo, 7);
  }

  const size_t totalBits = bw.bitsUsed();
  const size_t dataSyms = (totalBits + 3) / 4;

  // Build final burst: preamble + sync + data
  txSymLen = 0;

  for (uint16_t i = 0; i < PREAMBLE_LEN_SYMS; i++) txSymbols[txSymLen++] = PREAMBLE_SYMBOL;
  for (uint8_t i = 0; i < SYNC_LEN; i++)            txSymbols[txSymLen++] = SYNC_PATTERN[i];

  BitReader br(codedBitBuf, bw.bytesUsed());
  for (size_t s = 0; s < dataSyms; s++) {
    uint32_t nib;
    if (!br.readBits(nib, 4)) nib = 0;
    txSymbols[txSymLen++] = nibble_to_symbol_gray16((uint8_t)nib);
  }

  txSymPos = 0;
  txActive = true;
  lastSymMicros = micros();
}

// Set the current transmitted QAM symbol (0..15) by updating currentILevel/currentQLevel
static inline void tx_setSymbol(uint8_t sym) {
  sym &= 0x0F;
  uint8_t i_idx = (sym >> 2) & 0x3;
  uint8_t q_idx = (sym >> 0) & 0x3;
  currentILevel = idxToLevel(i_idx);
  currentQLevel = idxToLevel(q_idx);
}

// Step symbol scheduler (called frequently)
static void process_tx_symbols() {
  if (!txActive) return;

  uint32_t now = micros();
  if ((uint32_t)(now - lastSymMicros) >= SYMBOL_PERIOD_US) {
    lastSymMicros += SYMBOL_PERIOD_US;

    if (txSymPos < txSymLen) {
      tx_setSymbol(txSymbols[txSymPos++]);
    } else {
      // Done
      txActive = false;
      tx_setSymbol(0);
    }
  }
}

// 
// DAC output loop: continuous 40kHz sample updates
// 
static void generateSineWaveTables() {
  for (int i = 0; i < sineWaveSamples; i++) {
    float angle = 2.0f * PI * (float)i / (float)sineWaveSamples;
    sineWaveA[i] = sinf(angle);
    sineWaveB[i] = sinf(angle + PI / 2.0f);
  }
}

static void process_dac_output() {
  uint32_t now = micros();
  if ((uint32_t)(now - prevSampleMicros) >= (1000000UL / sampleRate)) {
    prevSampleMicros += (1000000UL / sampleRate);
    static int idx = 0;

    int8_t iLev = currentILevel;
    int8_t qLev = currentQLevel;

    float iAmp = (float)iLev * TX_AMP_SCALE;
    float qAmp = (float)qLev * TX_AMP_SCALE;

    int dacA = (int)(DAC_MID + sineWaveA[idx] * iAmp);
    int dacB = (int)(DAC_MID + sineWaveB[idx] * qAmp);

    dacA = constrain(dacA, 0, DAC_MAX);
    dacB = constrain(dacB, 0, DAC_MAX);

    myDac.analogWrite(0, dacA);
    myDac.analogWrite(1, dacB);

    idx = (idx + 1) % sineWaveSamples;
  }
}

// 
// USB input: buffer whole line, send on Enter
// 
static uint8_t usbPayload[MAX_PAYLOAD];
static uint16_t usbLen = 0;

static void process_usb_input() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;

    if (c == '\n') {
      // Send one RF packet containing the whole message
      if (usbLen > 0) {
        if (!txActive) {
          build_tx_burst(usbPayload, (uint8_t)usbLen);
        } else {
          Serial.println("[BUSY] TX in progress, message dropped (add a queue if you want).");
        }
      }
      usbLen = 0;
    } else {
      if (usbLen < MAX_PAYLOAD) {
        usbPayload[usbLen++] = (uint8_t)c;
      } else {
        // Reached max payload; auto-send on overflow
        if (!txActive) {
          build_tx_burst(usbPayload, (uint8_t)usbLen);
        } else {
          Serial.println("[BUSY] TX in progress, overflow dropped.");
        }
        usbLen = 0;
      }
    }
  }
}

static const int RX_I_PIN = 36; 
static const int RX_Q_PIN = 39; 
static const int RX_MID = 2048; // guess
static const int RX_SCALE = 450; 

static inline int targetCodeForLevel(int8_t level) {
  return RX_MID + (int)level * RX_SCALE;
}

static bool rx_getSymbol(uint8_t &symOut) {
  // For now, half duplex
  if (txActive) return false;

  int iValue = analogRead(RX_I_PIN);
  int qValue = analogRead(RX_Q_PIN);

  // Nearest of 16 target points in ADC code space
  int best = 0;
  int bestDist = INT_MAX;

  for (int si = 0; si < 16; si++) {
    uint8_t i_idx = (si >> 2) & 3;
    uint8_t q_idx = (si >> 0) & 3;
    int ti = targetCodeForLevel(idxToLevel(i_idx));
    int tq = targetCodeForLevel(idxToLevel(q_idx));
    int di = iValue - ti;
    int dq = qValue - tq;
    int dist = di * di + dq * dq;
    if (dist < bestDist) { bestDist = dist; best = si; }
  }

  // Gate: reject if too far away (tune)
  static const int GATE = 700; // codes
  if (bestDist > (GATE * GATE)) return false;

  symOut = (uint8_t)best;
  return true;
}

// RX framing state machine
enum class RxState { SEARCH_PREAMBLE, MATCH_SYNC, COLLECT_DATA };
static RxState rxState = RxState::SEARCH_PREAMBLE;
static uint16_t preCount = 0;
static uint8_t syncIdx = 0;

static uint8_t rxSymBuf[1100];
static size_t rxSymCount = 0;

static bool try_decode_frame_from_symbols(const uint8_t *syms, size_t symCount,
                                         uint8_t *outPayload, uint8_t &outLen) {
  // Convert symbols -> coded bits (Gray demap gives 4 coded bits)
  static uint8_t codedBits[700]; // 1100 syms *4 = 4400 bits = 550 bytes; 700 is safe
  BitWriter bw(codedBits, sizeof(codedBits));

  for (size_t i = 0; i < symCount; i++) {
    uint8_t codedNib = symbol_gray16_to_nibble(syms[i]); // 4 coded bits
    bw.writeBits(codedNib, 4);
  }

  BitReader br(codedBits, bw.bytesUsed());

  auto decode_next_byte = [&](uint8_t &outB) -> bool {
    uint32_t c1, c2;
    if (!br.readBits(c1, 7)) return false;
    if (!br.readBits(c2, 7)) return false;

    uint8_t n1, n2;
    bool corr1=false, corr2=false;
    if (!h74_decode_code((uint8_t)c1, n1, corr1)) return false;
    if (!h74_decode_code((uint8_t)c2, n2, corr2)) return false;

    outB = (n1 << 4) | (n2 & 0xF);
    return true;
  };

  uint8_t lenByte;
  if (!decode_next_byte(lenByte)) return false;
  if (lenByte > MAX_PAYLOAD) return false;

  // Need payload + CRC16 bytes
  const size_t needBytes = (size_t)lenByte + 2;

  static uint8_t frame[1 + MAX_PAYLOAD + 2];
  frame[0] = lenByte;

  for (size_t i = 0; i < needBytes; i++) {
    uint8_t b;
    if (!decode_next_byte(b)) return false;
    frame[1 + i] = b;
  }

  uint16_t rxCrc = ((uint16_t)frame[1 + lenByte] << 8) | frame[2 + lenByte];
  uint16_t calc = crc16_ccitt(frame, (size_t)lenByte + 1, 0xFFFF);
  if (rxCrc != calc) return false;

  outLen = lenByte;
  memcpy(outPayload, &frame[1], outLen);
  return true;
}

static uint8_t rxPayload[MAX_PAYLOAD];

static void rf_rx_process_symbol(uint8_t sym) {
  sym &= 0x0F;

  switch (rxState) {
    case RxState::SEARCH_PREAMBLE:
      if (sym == PREAMBLE_SYMBOL) {
        if (++preCount >= PREAMBLE_LEN_SYMS) {
          rxState = RxState::MATCH_SYNC;
          syncIdx = 0;
        }
      } else {
        preCount = 0;
      }
      break;

    case RxState::MATCH_SYNC:
      if (sym == SYNC_PATTERN[syncIdx]) {
        if (++syncIdx >= SYNC_LEN) {
          rxState = RxState::COLLECT_DATA;
          rxSymCount = 0;
        }
      } else {
        rxState = RxState::SEARCH_PREAMBLE;
        preCount = 0;
      }
      break;

    case RxState::COLLECT_DATA:
      if (rxSymCount < sizeof(rxSymBuf)) {
        rxSymBuf[rxSymCount++] = sym;

        if (rxSymCount >= 20) {
          uint8_t outLen = 0;
          if (try_decode_frame_from_symbols(rxSymBuf, rxSymCount, rxPayload, outLen)) {
            // Deliver whole message to USB only when CRC passes
            Serial.write(rxPayload, outLen);
            Serial.write('\n');

            rxState = RxState::SEARCH_PREAMBLE;
            preCount = 0;
          } else {
            // Prevent runaway buffer in bad conditions
            if (rxSymCount > 1000) {
              rxState = RxState::SEARCH_PREAMBLE;
              preCount = 0;
            }
          }
        }
      } else {
        rxState = RxState::SEARCH_PREAMBLE;
        preCount = 0;
      }
      break;
  }
}

static uint32_t lastRxSymMicros = 0;
static void process_rx_symbols() {
  // Sample one symbol per SYMBOL_PERIOD_US 
  uint32_t now = micros();
  if ((uint32_t)(now - lastRxSymMicros) >= SYMBOL_PERIOD_US) {
    lastRxSymMicros += SYMBOL_PERIOD_US;
    uint8_t sym;
    if (rx_getSymbol(sym)) {
      rf_rx_process_symbol(sym);
    }
  }
}

// 
// Setup / Loop
// 
void setup() {
  Serial.begin(USB_BAUD);
  delay(200);

  // SPI init
  SPI.begin(SCK_PIN, -1, MOSI_PIN);

  // PLL init
  adf4350_1.initialize(900000, PLL_REFERENCE_FREQ);
  adf4350_2.initialize(1000000, PLL_REFERENCE_FREQ);

  // DAC init
  myDac.begin();
  pinMode(DAC_LDAC_PIN, OUTPUT);
  digitalWrite(DAC_LDAC_PIN, HIGH); 
  // Build sine tables
  generateSineWaveTables();

  // Default symbol = 0
  tx_setSymbol(0);

  Serial.println("ESP32 modem ready.");
  Serial.println("Type a message (max 256 bytes) and press Enter to transmit.");
}

void loop() {
  // Keep DAC running tightly
  process_dac_output();

  // USB message buffering and send-on-enter
  process_usb_input();

  // Non-blocking TX symbol stepping
  process_tx_symbols();

  // RX symbol sampling + framing decode
  process_rx_symbols();
}
