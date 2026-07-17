// ============================================================================
// DRV8874 MOTOR TEST — ONE WHEEL AT A TIME (NEW LEDC API, SAFE SETTINGS)
// - PWM: 500 Hz, 10-bit (matches known-good test sketch)
// - Uses ledcAttach(pin, freq, res) + ledcWrite(pin, duty)
// - Includes MCP3008 ADC for current + battery
// - nFAULT is LOGGED only, does NOT stop motors
// ============================================================================

#include <Arduino.h>
#include <SPI.h>

// ------------------ DRV8874 pinout (PH/EN mode) ------------------
int DIR_PIN[4] = {  2,  5,  7,  8 };   // PH / DIR
int PWM_PIN[4] = { 14, 15, 16, 21 };   // EN / PWM

const int NSLEEP_PIN = 4;              // Shared nSLEEP
const int NFAULT_PIN = 6;              // Shared nFAULT (active LOW)

// ------------------ MCP3008 SPI pins ------------------
const int ADC_CS   = 10;
const int ADC_SCLK = 12;
const int ADC_MOSI = 11;
const int ADC_MISO = 13;

SPISettings adcSPI(1000000, MSBFIRST, SPI_MODE0);

// MCP3008 channels
enum { CH_FL = 0, CH_FR = 1, CH_RL = 2, CH_RR = 3, CH_VBATT = 4 };

// Scaling
static constexpr float ADC_REF_V     = 3.3f;
static constexpr float ADC_COUNTS_FS = 1023.0f;
static constexpr float BAT_DIV_RATIO = 3.0f / 10.5f;   // user-defined ratio
static constexpr float BAT_V_PER_ADC = (ADC_REF_V / BAT_DIV_RATIO) / ADC_COUNTS_FS;
static constexpr float AMP_PER_V     = 1.0f;           // 1 V = 1 A

// ------------------ LEDC PWM configuration (NEW API, SAFE) ------------------
const int PWM_FREQ = 8000;    // 500 Hz (matches working test)
const int PWM_RES  = 12;     // 10-bit => 0..1023
const int PWM_MAX  = (1 << PWM_RES) - 1;  // 1023

void setupPWM() {
  for (int i = 0; i < 4; i++) {
    // DIR pins
    pinMode(DIR_PIN[i], OUTPUT);
    digitalWrite(DIR_PIN[i], LOW);

    // Attach LEDC to PWM pins (same API & params as working sketch)
    bool ok = ledcAttach(PWM_PIN[i], PWM_FREQ, PWM_RES);
    if (!ok) {
      Serial.printf("[ERR ] ledcAttach failed on GPIO %d\n", PWM_PIN[i]);
    } else {
      ledcWrite(PWM_PIN[i], 0);  // start with 0 duty
      Serial.printf("[INIT] PWM on GPIO %d @ %d Hz, %d-bit\n",
                    PWM_PIN[i], PWM_FREQ, PWM_RES);
    }
  }
}

// duty in [-1.0, +1.0]
void setMotor(int wheel, float duty) {
  duty = constrain(duty, -1.0f, 1.0f);
  bool dir = (duty >= 0.0f);
  float mag = fabs(duty);

  uint32_t pwm = (uint32_t)(mag * PWM_MAX);

  digitalWrite(DIR_PIN[wheel], dir ? HIGH : LOW);
  ledcWrite(PWM_PIN[wheel], pwm);
}

// ------------------ MCP3008 helpers ------------------
uint16_t mcp3008_read(uint8_t ch) {
  SPI.beginTransaction(adcSPI);
  digitalWrite(ADC_CS, LOW);

  SPI.transfer(0x01);                          // start bit
  uint8_t b2 = SPI.transfer(0x80 | (ch << 4)); // single-ended + channel
  uint8_t b3 = SPI.transfer(0x00);             // dummy to clock data out

  digitalWrite(ADC_CS, HIGH);
  SPI.endTransaction();

  return ((b2 & 0x03) << 8) | b3;
}

// ------------------ ADC print ------------------
void printADC() {
  uint16_t rawFL = mcp3008_read(CH_FL);
  uint16_t rawFR = mcp3008_read(CH_FR);
  uint16_t rawRL = mcp3008_read(CH_RL);
  uint16_t rawRR = mcp3008_read(CH_RR);
  uint16_t rawVB = mcp3008_read(CH_VBATT);

  float vFL = rawFL * (ADC_REF_V / ADC_COUNTS_FS);
  float vFR = rawFR * (ADC_REF_V / ADC_COUNTS_FS);
  float vRL = rawRL * (ADC_REF_V / ADC_COUNTS_FS);
  float vRR = rawRR * (ADC_REF_V / ADC_COUNTS_FS);
  float Vbatt = rawVB * BAT_V_PER_ADC;

  Serial.printf("[ADC] FL: raw=%4d V=%.3f I=%.3f | ", rawFL, vFL, vFL * AMP_PER_V);
  Serial.printf("FR: raw=%4d V=%.3f I=%.3f | ", rawFR, vFR, vFR * AMP_PER_V);
  Serial.printf("RL: raw=%4d V=%.3f I=%.3f | ", rawRL, vRL, vRL * AMP_PER_V);
  Serial.printf("RR: raw=%4d V=%.3f I=%.3f | ", rawRR, vRR, vRR * AMP_PER_V);
  Serial.printf("VBATT: raw=%4d V=%.3f\n", rawVB, Vbatt);
}

// ------------------ FAULT LOGGING (no shutdown) ------------------
bool lastFaultLow = false;

void updateFaultLog() {
  bool isLow = (digitalRead(NFAULT_PIN) == LOW);

  if (isLow && !lastFaultLow) {
    Serial.println("[FAULT] nFAULT went LOW (fault TRIGGERED)");
  } else if (!isLow && lastFaultLow) {
    Serial.println("[FAULT] nFAULT went HIGH (fault CLEARED)");
  }

  lastFaultLow = isLow;
}

// ------------------ MAIN TEST ------------------
void spinWheel(int wheel) {
  static const char* names[4] = {"FL", "FR", "RL", "RR"};

  Serial.printf("\n=== Testing wheel %d (%s) ===\n", wheel, names[wheel]);

  // Forward
  Serial.println("Forward 30%...");
  for (int i = 0; i < 100; i++) {
    updateFaultLog();
    setMotor(wheel, 0.30f);
    printADC();
    delay(50);
  }

  setMotor(wheel, 0.0f);
  delay(500);

  // Reverse
  Serial.println("Reverse 30%...");
  for (int i = 0; i < 100; i++) {
    updateFaultLog();
    setMotor(wheel, -0.30f);
    printADC();
    delay(50);
  }

  setMotor(wheel, 0.0f);
  delay(500);
}

void setup() {
  Serial.begin(115200);
  delay(200);

  Serial.println("\n=== DRV8874 + MCP3008 SINGLE-WHEEL TEST (500 Hz, 10-bit) ===");

  // Wake drivers immediately
  pinMode(NSLEEP_PIN, OUTPUT);
  digitalWrite(NSLEEP_PIN, HIGH);
  Serial.println("[INIT] nSLEEP set HIGH, drivers awake");

  pinMode(NFAULT_PIN, INPUT_PULLUP);

  setupPWM();

  // MCP3008 SPI init
  pinMode(ADC_CS, OUTPUT);
  digitalWrite(ADC_CS, HIGH);
  SPI.begin(ADC_SCLK, ADC_MISO, ADC_MOSI, ADC_CS);

  Serial.println("Starting tests...");
}

void loop() {
  for (int w = 0; w < 4; w++) {
    spinWheel(w);
    delay(1000);
  }

  Serial.println("\n=== Cycle complete — restarting ===\n");
  delay(2000);
}
