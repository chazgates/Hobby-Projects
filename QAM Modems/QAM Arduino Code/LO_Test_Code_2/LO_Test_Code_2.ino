#include <SPI.h>
#include <ADF4350.h>

// SPI and ADF4350 settings
#define SCK_PIN 18
#define MOSI_PIN 23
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

void setup() {
  // Set up Serial Monitor
  Serial.begin(115200);

  // Configure LD pins as inputs
  pinMode(ADF4350_1_LD_PIN, INPUT);
  pinMode(ADF4350_2_LD_PIN, INPUT);

  // Initialize SPI
  SPI.begin(SCK_PIN, -1, MOSI_PIN);

  // Initialize ADF4350 PLLs
  adf4350_1.initialize(900000, PLL_REFERENCE_FREQ);
  adf4350_2.initialize(1000000, PLL_REFERENCE_FREQ);

  // Optionally, set RF power level if needed
  // adf4350_1.setRfPower(0); // Default -4dBm
  // adf4350_2.setRfPower(0);
}

void loop() {
  // Continuously check and report lock status every 2 seconds
  checkLockStatus();
  delay(2000);
}

// Function to check and report lock status
void checkLockStatus() {
  bool pll1_locked = digitalRead(ADF4350_1_LD_PIN);
  bool pll2_locked = digitalRead(ADF4350_2_LD_PIN);

  Serial.print("ADF4350 #1 Lock Status: ");
  Serial.println(pll1_locked ? "Locked" : "Not Locked");

  Serial.print("ADF4350 #2 Lock Status: ");
  Serial.println(pll2_locked ? "Locked" : "Not Locked");

  if (!pll1_locked || !pll2_locked) {
    Serial.println("Warning: One or both PLLs are not locked!");
  }
}
