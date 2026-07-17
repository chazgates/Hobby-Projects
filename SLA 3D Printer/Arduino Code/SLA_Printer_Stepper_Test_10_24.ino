// Pin assignments
#define DIR_PIN 10    // GP10 for direction
#define STEP_PIN 11   // GP11 for step signal
#define STEPS_PER_REV 1600  // Adjusted for 1/8 microstepping (200 * 8)

void setup() {
  // Initialize motor control pins
  pinMode(DIR_PIN, OUTPUT);
  pinMode(STEP_PIN, OUTPUT);
}

void loop() {
  // Move forward one revolution
  digitalWrite(DIR_PIN, HIGH);  // Set direction to forward
  moveStepper(STEPS_PER_REV);   // Move one revolution forward

  delay(1000);  // Wait for a second

  // Move backward one revolution
  digitalWrite(DIR_PIN, LOW);   // Set direction to backward
  moveStepper(STEPS_PER_REV);   // Move one revolution backward

  delay(1000);  // Wait for a second
}

// Function to move the stepper motor continuously
void moveStepper (int steps) {
  for (int i = 0; i < steps; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(500);  // 0.5 ms high pulse (adjust for speed)
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(500);  // 0.5 ms low pulse
  }
}
