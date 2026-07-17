const int ENDSTOP_PIN = 33;

const int STEP_PIN = 25;
const int DIR_PIN  = 26;
const int EN_PIN   = 32;   // DRV8825 nENBL, active LOW

const int FULL_STEPS_PER_REV = 200;
const int MICROSTEP_MULTIPLIER = 8; // half-step
const int STEPS_PER_REV = FULL_STEPS_PER_REV * MICROSTEP_MULTIPLIER;

const int REVOLUTIONS = 3;
const int TOTAL_STEPS = STEPS_PER_REV * REVOLUTIONS;

const float RPM = 30.0;
const float STEPS_PER_SECOND = (RPM / 60.0) * STEPS_PER_REV;
const unsigned long STEP_PERIOD_US = 1000000.0 / STEPS_PER_SECOND;

const unsigned int STEP_PULSE_HIGH_US = 10;

void enableDriver() {
  digitalWrite(EN_PIN, HIGH);  // transistor ON → driver EN LOW → enabled
}

void disableDriver() {
  digitalWrite(EN_PIN, LOW);   // transistor OFF → pull-up → driver EN HIGH → disabled
}

void stepMotor(int steps, bool direction) {
  digitalWrite(DIR_PIN, direction);
  delay(10);

  const unsigned long START_PERIOD_US = 3000;   // slow start
  const unsigned long TARGET_PERIOD_US = STEP_PERIOD_US;
  const int RAMP_STEPS = 400;                   // adjust this

  for (int i = 0; i < steps; i++) {
    unsigned long currentPeriod;


    // Acceleration ramp at beginning
    if (i < RAMP_STEPS) {
      currentPeriod = START_PERIOD_US - 
        ((START_PERIOD_US - TARGET_PERIOD_US) * i / RAMP_STEPS);
    }
    // Deceleration ramp at end
    else if (i > steps - RAMP_STEPS) {
      int remaining = steps - i;
      currentPeriod = START_PERIOD_US - 
        ((START_PERIOD_US - TARGET_PERIOD_US) * remaining / RAMP_STEPS);
    }
    // Constant speed
    else {
      currentPeriod = TARGET_PERIOD_US;
    }

    if (currentPeriod <= STEP_PULSE_HIGH_US) {
      currentPeriod = STEP_PULSE_HIGH_US + 1;
    }

    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(STEP_PULSE_HIGH_US);

    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(currentPeriod - STEP_PULSE_HIGH_US);
  }
}

void setup() {

  pinMode(EN_PIN, OUTPUT);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);

  // Force safe startup states immediately
  digitalWrite(EN_PIN, LOW);   // disable driver
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);

  delay(200);

  Serial.begin(115200);

  pinMode(ENDSTOP_PIN, INPUT_PULLUP);

  Serial.println("Blind motor node test starting...");
  Serial.print("Steps per rev: ");
  Serial.println(STEPS_PER_REV);
  Serial.print("Total steps per move: ");
  Serial.println(TOTAL_STEPS);
  Serial.print("Step period us: ");
  Serial.println(STEP_PERIOD_US);
}

void loop() {
  Serial.print("Endstop state: ");
  Serial.println(digitalRead(ENDSTOP_PIN) == LOW ? "TRIGGERED" : "OPEN");

  // ENABLE DRIVER
  Serial.println("Enabling driver");
  enableDriver();
  delay(50);  // let current stabilize

  Serial.println("Moving forward 3 revolutions");
  stepMotor(TOTAL_STEPS, true);

   // DISABLE DRIVER
  Serial.println("Disabling driver");
  disableDriver();

  delay(2000);

  // ENABLE DRIVER
  Serial.println("Enabling driver");
  enableDriver();
  delay(50);  // let current stabilize

  Serial.println("Moving backward 3 revolutions");
  stepMotor(TOTAL_STEPS, false);

  // DISABLE DRIVER
  Serial.println("Disabling driver");
  disableDriver();

  delay(2000);
}