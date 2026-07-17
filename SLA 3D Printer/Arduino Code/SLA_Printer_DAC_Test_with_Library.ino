#include <MCP48xx.h>
#include <math.h>

#define CS_PIN 17   // Chip Select (Slave Select) on GP17
#define CLK_PIN 18  // Clock on GP18 (default SPI0 SCK)
#define MOSI_PIN 19 // MOSI on GP19 (default SPI0 MOSI)

MCP4822 dac(CS_PIN);

// Constants for sine wave generation
const float frequency = 1000.0; // 1 kHz frequency
const float pi = 3.14159;
const float sampleRate = 100000; // 100 kHz sample rate for smoother waveforms
const float increment = (2 * pi * frequency) / sampleRate;
float phaseA = 0.0; // Phase for sine wave
float phaseB = pi / 2; // Phase for cosine wave (90-degree shift)

// Setup function
void setup() {
    // Initialize the MCP4822 instance
    dac.init();

    // Turn on both channels
    dac.turnOnChannelA();
    dac.turnOnChannelB();

    // Configure channels for high gain
    dac.setGainA(MCP4822::High);
    dac.setGainB(MCP4822::High);

    // Set up SPI pins explicitly (optional but recommended for clarity)
    SPI.setSCK(CLK_PIN);
    SPI.setTX(MOSI_PIN);
}

// Loop function
void loop() {
    // Generate sine wave for Channel A
    int voltageA = 2048 + 2047 * sin(phaseA); // Mid-point 2048 with 12-bit resolution
    dac.setVoltageA(voltageA);

    // Generate cosine wave for Channel B
    int voltageB = 2048 + 2047 * sin(phaseB); // Mid-point 2048 with 12-bit resolution
    dac.setVoltageB(voltageB);

    // Send the updated values to the MCP4822
    dac.updateDAC();

    // Increment the phase angles
    phaseA += increment;
    phaseB += increment;

    // Wrap around if the phase exceeds 2π
    if (phaseA >= 2 * pi) phaseA -= 2 * pi;
    if (phaseB >= 2 * pi) phaseB -= 2 * pi;

    // Small delay to match the sample rate
    delayMicroseconds(10);
}
