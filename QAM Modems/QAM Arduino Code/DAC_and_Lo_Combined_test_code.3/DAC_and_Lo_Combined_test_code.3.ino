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

// Timer for sine wave generation
unsigned long previousMicros = 0;
const int freq = 1000; // 1kHz sine wave frequency
const int sampleRate = 40000; // 40k samples per second for smooth waveform
const int sineWaveSamples = 360;
int sineWaveA[sineWaveSamples];
int sineWaveB[sineWaveSamples];

void setup() {
  // Set up Serial Monitor
  Serial.begin(115200);

  // Initialize SPI
  SPI.begin(SCK_PIN, -1, MOSI_PIN);

  // Initialize ADF4350 PLLs
  adf4350_1.initialize(900000, PLL_REFERENCE_FREQ);
  adf4350_2.initialize(1000000, PLL_REFERENCE_FREQ);

  // Initialize DAC
  myDac.begin();

  // Generate sine wave samples
  generateSineWave();

  // Start with DAC outputs at mid-scale (2048)
  myDac.analogWrite(0, 2048); // Channel A
  myDac.analogWrite(1, 2048); // Channel B
}

void loop() {
  // Generate two sine waves 90 degrees apart
  unsigned long currentMicros = micros();
  if (currentMicros - previousMicros >= (1000000 / sampleRate)) {
    static int index = 0;

    myDac.analogWrite(0, sineWaveA[index]); // Channel A output
    myDac.analogWrite(1, sineWaveB[index]); // Channel B output

    index = (index + 1) % sineWaveSamples; // Loop over the samples
    previousMicros = currentMicros;
  }
}

void generateSineWave() {
  for (int i = 0; i < sineWaveSamples; i++) {
    float angle = (2.0 * PI * i) / sineWaveSamples;
    sineWaveA[i] = 2048 + 2047 * sin(angle);             // 0-degree sine wave
    sineWaveB[i] = 2048 + 2047 * sin(angle + PI / 2);    // 90-degree sine wave
  }
}
