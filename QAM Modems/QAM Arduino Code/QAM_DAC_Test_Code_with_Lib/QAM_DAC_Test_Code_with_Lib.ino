#include <SPI.h>
#include <MCP492X.h>

// SPI and DAC settings
#define SCK_PIN 18
#define MOSI_PIN 23
#define DAC_CS_PIN 5
#define DAC_LDAC_PIN 21

// Create MCP4922 DAC object
MCP492X myDac(DAC_CS_PIN);

// Timer for sine wave generation
unsigned long previousMicros = 0;
const int freq = 100; // 100Hz sine wave frequency
const int sampleRate = 2000; // 2k samples per second for slower waveform
const int sineWaveSamples = 180;
int sineWaveA[sineWaveSamples];
int sineWaveB[sineWaveSamples];

void setup() {
  // Set up Serial Monitor
  Serial.begin(115200);

  // Initialize SPI
  SPI.begin(SCK_PIN, -1, MOSI_PIN, DAC_CS_PIN);

  // Configure LDAC pin
  pinMode(DAC_LDAC_PIN, OUTPUT);
  digitalWrite(DAC_LDAC_PIN, HIGH); // Keep LDAC high (inactive) until we need to sync

  // Initialize DAC
  myDac.begin();

  // Generate sine wave samples
  generateSineWave();

  // Start with DAC outputs at mid-scale (2048)
  myDac.analogWrite(0, 2048); // Channel A
  myDac.analogWrite(1, 2048); // Channel B
  toggleLDAC(); // Sync initial output
}

void loop() {
  // Generate two sine waves 90 degrees apart
  unsigned long currentMicros = micros();
  if (currentMicros - previousMicros >= (1000000 / sampleRate)) {
    static int index = 0;

    // Manually handle CS if needed
    digitalWrite(DAC_CS_PIN, LOW);
    myDac.analogWrite(0, sineWaveA[index]); // Channel A output
    digitalWrite(DAC_CS_PIN, HIGH);

    digitalWrite(DAC_CS_PIN, LOW);
    myDac.analogWrite(1, sineWaveB[index]); // Channel B output
    digitalWrite(DAC_CS_PIN, HIGH);

    // Toggle LDAC to update both channels simultaneously
    toggleLDAC();

    index = (index + 1) % sineWaveSamples; // Loop over the samples
    previousMicros = currentMicros;
  }
}

void generateSineWave() {
  for (int i = 0; i < sineWaveSamples; i++) {
    float angle = (2.0 * PI * i) / sineWaveSamples;
    sineWaveA[i] = 2048 + 1023 * sin(angle);             // 0-degree sine wave
    sineWaveB[i] = 2048 + 1023 * sin(angle + PI / 2);    // 90-degree sine wave
  }
}

// Function to toggle LDAC for synchronized DAC updates
void toggleLDAC() {
  digitalWrite(DAC_LDAC_PIN, LOW); // Pulse LDAC low
  delayMicroseconds(1);            // Short delay to ensure proper toggling
  digitalWrite(DAC_LDAC_PIN, HIGH); // Return LDAC high
}
