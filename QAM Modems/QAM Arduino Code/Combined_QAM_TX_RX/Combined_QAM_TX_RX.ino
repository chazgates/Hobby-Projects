#include <SPI.h>
#include <ADF4350.h>
#include <MCP492X.h>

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

// Create ADF4350 objects
ADF4350 adf4350_1(ADF4350_1_LE_PIN);
ADF4350 adf4350_2(ADF4350_2_LE_PIN);

// Create MCP4922 DAC object
MCP492X myDac(DAC_CS_PIN);

// Sine wave parameters
const int sineWaveSamples = 256; // Number of samples per cycle
const int sineTableMaxValue = 2047; // Max value for DAC output (12-bit resolution: 0 to 4095)
float sineWaveA[sineWaveSamples];
float sineWaveB[sineWaveSamples];

// Timing variables
const int sampleRate = 40000; // 40 kHz sample rate
unsigned long previousMicros = 0;

// Current QAM amplitudes
float currentIAmplitude = 0;
float currentQAmplitude = 0;

// QAM constellation points (normalized)
const float qamConstellation[16][2] = {
  {-3, -3}, {-3, -1}, {-3,  1}, {-3,  3},
  {-1, -3}, {-1, -1}, {-1,  1}, {-1,  3},
  { 1, -3}, { 1, -1}, { 1,  1}, { 1,  3},
  { 3, -3}, { 3, -1}, { 3,  1}, { 3,  3}
};

void setup() {
  // Initialize Serial for communication
  Serial.begin(115200);

  // Initialize SPI
  SPI.begin(SCK_PIN, -1, MOSI_PIN);

  // Initialize ADF4350 PLLs
  adf4350_1.initialize(900000, PLL_REFERENCE_FREQ);
  adf4350_2.initialize(1000000, PLL_REFERENCE_FREQ);

  // Initialize DAC
  myDac.begin();

  // Generate sine wave tables
  generateSineWaveTables();
}

void loop() {
  // Check for data on Serial port
  if (Serial.available()) {
    char mode = Serial.read();
    if (mode == 'T') { // Transmit mode
      handleTransmit();
    } else if (mode == 'R') { // Receive mode
      handleReceive();
    }
  }

  // Generate sine waves with current amplitudes
  unsigned long currentMicros = micros();
  if (currentMicros - previousMicros >= (1000000 / sampleRate)) {
    static int index = 0;

    int dacValueA = sineWaveA[index] * currentIAmplitude + sineTableMaxValue;
    int dacValueB = sineWaveB[index] * currentQAmplitude + sineTableMaxValue;

    myDac.analogWrite(0, constrain(dacValueA, 0, 4095)); // Channel A
    myDac.analogWrite(1, constrain(dacValueB, 0, 4095)); // Channel B

    index = (index + 1) % sineWaveSamples;
    previousMicros = currentMicros;
  }
}

void handleTransmit() {
  // Wait for QAM symbol index from Serial
  while (Serial.available() < 1);
  int symbolIndex = Serial.read();

  // Set current amplitudes based on QAM symbol
  currentIAmplitude = qamConstellation[symbolIndex][0];
  currentQAmplitude = qamConstellation[symbolIndex][1];
}

void handleReceive() {
  // Read ADC values (simulated for now)
  int iValue = analogRead(36); // Channel A
  int qValue = analogRead(39); // Channel B

  // Map ADC values to QAM symbol
  int closestSymbol = 0;
  int minDistance = INT_MAX;

  for (int i = 0; i < 16; i++) {
    int targetI = map(qamConstellation[i][0], -3, 3, 0, 4095);
    int targetQ = map(qamConstellation[i][1], -3, 3, 0, 4095);

    int distance = sq(iValue - targetI) + sq(qValue - targetQ);
    if (distance < minDistance) {
      minDistance = distance;
      closestSymbol = i;
    }
  }

  // Ensure distance is within margin of error
  if (minDistance < sq(500)) { // Adjustable margin
    Serial.write(closestSymbol); // Send symbol back to Python
  } else {
    Serial.write(255); // Indicate invalid symbol
  }
}

void generateSineWaveTables() {
  for (int i = 0; i < sineWaveSamples; i++) {
    float angle = 2.0 * PI * i / sineWaveSamples;
    sineWaveA[i] = sin(angle);             // 0-degree sine wave
    sineWaveB[i] = sin(angle + PI / 2);    // 90-degree sine wave
  }
}
