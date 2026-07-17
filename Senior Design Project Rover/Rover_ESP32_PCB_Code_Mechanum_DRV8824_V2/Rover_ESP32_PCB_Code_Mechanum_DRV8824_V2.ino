/*
 * ESP32-S3 Mecanum Rover Controller - DRV8874 + Encoders + MCP3008
 *
 * Same as before, but PWM now uses the Arduino LEDC API:
 *  - 12-bit, 8 kHz (matches tested-good settings)
 *  - ledcAttach(pin, freq, res) + ledcWrite(pin, duty)
 */

#include <Arduino.h>
#include <SPI.h>
#include "driver/pcnt.h"   // keep PCNT for encoders

// ============================================================================
// UART CONFIGURATION (Pi <-> ESP32)
// ============================================================================

#define UART_BAUD 1000000
#define UART_RX   18
#define UART_TX   17

// ============================================================================
// DRV8874 MOTOR & ENCODER PIN MAPPING
// ============================================================================

// Motor 0 (Front Left)
#define M0_DIR  2   // PH
#define M0_PWM 14   // EN/IN

// Motor 1 (Front Right)
#define M1_DIR  5
#define M1_PWM 15

// Motor 2 (Rear Left)
#define M2_DIR  7
#define M2_PWM 16

// Motor 3 (Rear Right)
#define M3_DIR  8
#define M3_PWM 21

// Grouped DRV8874 supervision pins
#define NSLEEP_PIN 4   // Shared enable: HIGH = drivers active
#define NFAULT_PIN 6   // Shared open-drain nFAULT (wired-OR, pull-up)

// Encoder pins (per wheel: A/B)
#define ENC0_A 36
#define ENC0_B 35
#define ENC1_A 37
#define ENC1_B 38
#define ENC2_A 40
#define ENC2_B 39
#define ENC3_A 41
#define ENC3_B 42

static const int TICKS_PER_REV = 5400;   // 60 points but with a 90:1 gear reduction

// ============================================================================
// MCP3008 (ADC) SPI PINOUT & SCALING
// ============================================================================

#define ADC_CS   10
#define ADC_SCLK 12
#define ADC_MOSI 11
#define ADC_MISO 13

SPISettings adcSPI(1000000, MSBFIRST, SPI_MODE0);

// Channel mapping
enum {
  CH_FL = 0,  // Front Left current
  CH_FR = 1,  // Front Right current
  CH_RL = 2,  // Rear Left current
  CH_RR = 3,  // Rear Right current
  CH_VBATT = 4
};

static constexpr float ADC_REF_V     = 3.3f;
static constexpr float ADC_COUNTS_FS = 1023.0f;   // 10-bit ADC

// Current: 1 V = 1 A (simple)
static inline float adcCountsToVolts(uint16_t counts) {
  return (counts * (ADC_REF_V / ADC_COUNTS_FS));
}

// Battery: Vadc = Vbatt * (3 / 10.5) => Vbatt = Vadc * (10.5 / 3)
static constexpr float VBATT_GAIN = (10.5f / 3.0f);  // ~3.5x

// Battery voltage per ADC count:
static constexpr float VBATT_PER_COUNT =
  (ADC_REF_V / ADC_COUNTS_FS) * VBATT_GAIN;         // ≈ 0.01129 V/count

// ============================================================================
// PWM (LEDC) CONFIGURATION FOR DRV8874 (PH/EN) - NEW ARDUINO API
// ============================================================================

// What we learned: 12-bit @ 8 kHz works reliably on these pins.
static const int PWM_FREQ_HZ  = 8000;   // 8 kHz
static const int PWM_RES_BITS = 12;     // 12-bit => 0..4095
static const int PWM_MAX      = (1 << PWM_RES_BITS) - 1;

// ============================================================================
// KINEMATICS / GEOMETRY
// ============================================================================

static constexpr float R_WHEEL = 0.047f;   // wheel radius [m]
static constexpr float Lx      = 0.0975f;    // half front-back distance (actual)
static constexpr float Ly      = 0.1050f;    // half left-right distance 
static constexpr float L_SUM   = (Lx + Ly);

// Command limits & slew
static constexpr float VX_MAX   = 0.6f;
static constexpr float VY_MAX   = 0.6f;
static constexpr float WZ_MAX   = 2.5f;   // rad/s
static constexpr float VX_SLEW  = 0.9f;   // m/s^2
static constexpr float VY_SLEW  = 0.9f;
static constexpr float WZ_SLEW  = 3.5f;   // rad/s^2

// Control rates
static constexpr float CTRL_HZ = 1000.0f;   // 1 kHz control loop
static constexpr float TLM_HZ  = 50.0f;     // 50 Hz telemetry

// ============================================================================
// DEBUG FLAGS & WATCHDOG
// ============================================================================

#define DEBUG_VERBOSE   0
#define DEBUG_COMMANDS  1

#define WATCHDOG_TIMEOUT_MS 500     // if no command, velocity -> 0

// ============================================================================
// GLOBAL STATE
// ============================================================================

HardwareSerial &PiSerial = Serial1;

struct MotorState {
  int dir_pin;
  int pwm_pin;
  float speed_pct;            // -100..+100 (for debug / telem only)
};

MotorState motors[4];

// Commanded body velocities
float cmd_vx    = 0.0f;
float cmd_vy    = 0.0f;
float cmd_omega = 0.0f;

// Slewed (rate-limited) velocities
float vx_slew = 0.0f;
float vy_slew = 0.0f;
float wz_slew = 0.0f;

// Per-wheel desired and measured speeds (rad/s)
float wheelSpdSP[4] = {0,0,0,0};
float wheelSpd[4]   = {0,0,0,0};
float wheelDuty[4]  = {0,0,0,0};   // -1..+1

// Odometry (from slewed body velocities)
float odom_x = 0.0f;
float odom_y = 0.0f;
float odom_theta = 0.0f;

// Watchdog / telemetry
unsigned long last_command_time = 0;
unsigned long last_telemetry_time = 0;

// Fault tracking (shared nFAULT)
uint32_t faultsMask = 0;

// System state
bool motors_enabled = true;

// Helper clamps
static inline float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float slew(float target, float current, float max_rate, float dt) {
  float delta = target - current;
  float step  = max_rate * dt;
  if (delta >  step) delta =  step;
  if (delta < -step) delta = -step;
  return current + delta;
}

// ============================================================================
// MCP3008 LOW-LEVEL READ
// ============================================================================

static uint16_t mcp3008_read(uint8_t ch) {
  uint8_t tx1 = 0b00000001;
  uint8_t tx2 = 0b10000000 | ((ch & 0x07) << 4);

  SPI.beginTransaction(adcSPI);
  digitalWrite(ADC_CS, LOW);
  (void)SPI.transfer(tx1);
  uint8_t b2 = SPI.transfer(tx2);
  uint8_t b3 = SPI.transfer(0);
  digitalWrite(ADC_CS, HIGH);
  SPI.endTransaction();

  return ((b2 & 0x03) << 8) | b3;   // 10-bit result
}

// ============================================================================
// ENCODER SETUP (PCNT 0..3)
// ============================================================================

static void setupPCNTUnit(pcnt_unit_t unit, int pinA, int pinB) {
  pinMode(pinA, INPUT_PULLUP);
  pinMode(pinB, INPUT_PULLUP);

  pcnt_config_t cfg = {};
  cfg.unit           = unit;
  cfg.counter_h_lim  = 32767;
  cfg.counter_l_lim  = -32768;

  // Channel 0
  cfg.channel        = PCNT_CHANNEL_0;
  cfg.pulse_gpio_num = pinA;
  cfg.ctrl_gpio_num  = pinB;
  cfg.pos_mode       = PCNT_COUNT_INC;
  cfg.neg_mode       = PCNT_COUNT_DEC;
  cfg.lctrl_mode     = PCNT_MODE_REVERSE;
  cfg.hctrl_mode     = PCNT_MODE_KEEP;
  pcnt_unit_config(&cfg);

  // Channel 1
  cfg.channel        = PCNT_CHANNEL_1;
  cfg.pulse_gpio_num = pinB;
  cfg.ctrl_gpio_num  = pinA;
  cfg.pos_mode       = PCNT_COUNT_DEC;
  cfg.neg_mode       = PCNT_COUNT_INC;
  cfg.lctrl_mode     = PCNT_MODE_REVERSE;
  cfg.hctrl_mode     = PCNT_MODE_KEEP;
  pcnt_unit_config(&cfg);

  pcnt_set_filter_value(unit, 120); // ~1.5us @ 80MHz APB
  pcnt_filter_enable(unit);

  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

void initEncoders() {
  setupPCNTUnit(PCNT_UNIT_0, ENC0_A, ENC0_B);
  setupPCNTUnit(PCNT_UNIT_1, ENC1_A, ENC1_B);
  setupPCNTUnit(PCNT_UNIT_2, ENC2_A, ENC2_B);
  setupPCNTUnit(PCNT_UNIT_3, ENC3_A, ENC3_B);
}

// ============================================================================
// LEDC PWM SETUP (DRV8874) - NEW ARDUINO API
// ============================================================================

void setupPWM() {
  const int DIR_PINS[4] = { M0_DIR, M1_DIR, M2_DIR, M3_DIR };
  const int PWM_PINS[4] = { M0_PWM, M1_PWM, M2_PWM, M3_PWM };

  Serial.println("  Configuring DRV8874 pins (DIR + PWM, 12-bit @ 8 kHz):");
  Serial.println("  Motor  | DIR Pin | PWM Pin | Status");
  Serial.println("  -------|---------|---------|--------");

  for (int i = 0; i < 4; i++) {
    motors[i].dir_pin   = DIR_PINS[i];
    motors[i].pwm_pin   = PWM_PINS[i];
    motors[i].speed_pct = 0.0f;

    pinMode(motors[i].dir_pin, OUTPUT);
    digitalWrite(motors[i].dir_pin, LOW);

    bool ok = ledcAttach(motors[i].pwm_pin, PWM_FREQ_HZ, PWM_RES_BITS);
    if (!ok) {
      Serial.printf("  M%d     | GPIO%-3d | GPIO%-3d | LEDC ATTACH FAILED\n",
                    i, motors[i].dir_pin, motors[i].pwm_pin);
    } else {
      ledcWrite(motors[i].pwm_pin, 0);
      Serial.printf("  M%d     | GPIO%-3d | GPIO%-3d | OK\n",
                    i, motors[i].dir_pin, motors[i].pwm_pin);
    }
  }
  Serial.println();
}

static inline void pwmSetDuty(int motor_id, float duty) {
  duty = clampf(duty, -1.0f, 1.0f);
  bool dir = (duty >= 0.0f);
  uint32_t d = (uint32_t)(fabsf(duty) * PWM_MAX);

  digitalWrite(motors[motor_id].dir_pin, dir ? HIGH : LOW);
  ledcWrite(motors[motor_id].pwm_pin, d);
}

void setMotorSpeed(uint8_t motor_id, int16_t speed_pct) {
  if (motor_id >= 4) return;

  speed_pct = constrain(speed_pct, -100, 100);
  motors[motor_id].speed_pct = speed_pct;

  float duty = (float)speed_pct / 100.0f;
  pwmSetDuty(motor_id, duty);

#if DEBUG_VERBOSE
  const char* motor_names[] = {"FL", "FR", "RL", "RR"};
  Serial.printf("  M%d (%s): %d%%, duty=%.3f\n",
                motor_id, motor_names[motor_id], speed_pct, duty);
#endif
}

void stopAllMotors() {
  for (int i = 0; i < 4; i++) {
    setMotorSpeed(i, 0);
  }
}

// ============================================================================
// MECANUM KINEMATICS 
// ============================================================================

void mecanumKinematics(float vx, float vy, float omega) {
  float fl_vel = ( +vx - vy - L_SUM * omega ) / R_WHEEL;
  float fr_vel = ( +vx + vy + L_SUM * omega ) / R_WHEEL;
  float rl_vel = ( +vx + vy - L_SUM * omega ) / R_WHEEL;
  float rr_vel = ( +vx - vy + L_SUM * omega ) / R_WHEEL;

  wheelSpdSP[0] = fl_vel;
  wheelSpdSP[1] = fr_vel;
  wheelSpdSP[2] = rl_vel;
  wheelSpdSP[3] = rr_vel;
}

// ============================================================================
// COMMAND PROCESSING (unchanged)
// ============================================================================

void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

#if DEBUG_COMMANDS
  Serial.print("[CMD] Processing: '");
  Serial.print(cmd);
  Serial.println("'");
#endif

  if (cmd.startsWith("SET_VXYW,")) {
    int c1 = cmd.indexOf(',', 8);
    int c2 = cmd.indexOf(',', c1 + 1);
    if (c1 > 0 && c2 > 0) {
      cmd_vx    = cmd.substring(8, c1).toFloat();
      cmd_vy    = cmd.substring(c1 + 1, c2).toFloat();
      cmd_omega = cmd.substring(c2 + 1).toFloat();
    }
  } else if (cmd.startsWith("SET_VXY,")) {
    int c1 = cmd.indexOf(',', 8);
    int c2 = cmd.indexOf(',', c1 + 1);
    if (c1 > 0 && c2 > 0) {
      cmd_vx    = cmd.substring(8, c1).toFloat();
      cmd_vy    = cmd.substring(c1 + 1, c2).toFloat();
      cmd_omega = cmd.substring(c2 + 1).toFloat();
    }
  }

  if (cmd.startsWith("SET_VXY") || cmd.startsWith("SET_VXYW")) {
    Serial.println("------------------------------------");
    Serial.printf("MECANUM Command:\n");
    Serial.printf("  Vx (forward): %.3f m/s\n", cmd_vx);
    Serial.printf("  Vy (strafe):  %.3f m/s\n", cmd_vy);
    Serial.printf("  ω (rotate):   %.3f rad/s\n", cmd_omega);

    if (motors_enabled) {
      mecanumKinematics(cmd_vx, cmd_vy, cmd_omega);
      Serial.println("Motors updated (setpoints)!");
    } else {
      Serial.println("WARNING: Motors disabled!");
    }
    Serial.println("------------------------------------\n");

    last_command_time = millis();
    PiSerial.printf("ACK,SET_VXYW,%.3f,%.3f,%.3f\n", cmd_vx, cmd_vy, cmd_omega);
  }
  else if (cmd.startsWith("SET_VW,")) {
    int c1 = cmd.indexOf(',', 7);
    if (c1 > 0) {
      cmd_vx    = cmd.substring(7, c1).toFloat();
      cmd_vy    = 0.0f;
      cmd_omega = cmd.substring(c1 + 1).toFloat();

      Serial.printf("Legacy SET_VW: vx=%.3f, omega=%.3f\n", cmd_vx, cmd_omega);

      if (motors_enabled) {
        mecanumKinematics(cmd_vx, cmd_vy, cmd_omega);
      }

      last_command_time = millis();
      PiSerial.printf("ACK,SET_VW,%.3f,%.3f\n", cmd_vx, cmd_omega);
    }
  }
  else if (cmd.equals("FORWARD")) {
    cmd_vx = 0.3; cmd_vy = 0.0; cmd_omega = 0.0;
    if (motors_enabled) mecanumKinematics(cmd_vx, cmd_vy, cmd_omega);
    last_command_time = millis();
  }
  else if (cmd.equals("BACKWARD")) {
    cmd_vx = -0.3; cmd_vy = 0.0; cmd_omega = 0.0;
    if (motors_enabled) mecanumKinematics(cmd_vx, cmd_vy, cmd_omega);
    last_command_time = millis();
  }
  else if (cmd.equals("LEFT")) {
    cmd_vx = 0.0; cmd_vy = -0.3; cmd_omega = 0.0;
    if (motors_enabled) mecanumKinematics(cmd_vx, cmd_vy, cmd_omega);
    last_command_time = millis();
  }
  else if (cmd.equals("RIGHT")) {
    cmd_vx = 0.0; cmd_vy = 0.3; cmd_omega = 0.0;
    if (motors_enabled) mecanumKinematics(cmd_vx, cmd_vy, cmd_omega);
    last_command_time = millis();
  }
  else if (cmd.equals("ROTLEFT")) {
    cmd_vx = 0.0; cmd_vy = 0.0; cmd_omega = 1.0;
    if (motors_enabled) mecanumKinematics(cmd_vx, cmd_vy, cmd_omega);
    last_command_time = millis();
  }
  else if (cmd.equals("ROTRIGHT")) {
    cmd_vx = 0.0; cmd_vy = 0.0; cmd_omega = -1.0;
    if (motors_enabled) mecanumKinematics(cmd_vx, cmd_vy, cmd_omega);
    last_command_time = millis();
  }
  else if (cmd.equals("STOP")) {
    cmd_vx = 0.0; cmd_vy = 0.0; cmd_omega = 0.0;
    stopAllMotors();
    last_command_time = millis();
  }
  else if (cmd.equals("ESTOP")) {
    Serial.println("\n!!! EMERGENCY STOP !!!");
    stopAllMotors();
    cmd_vx = 0.0; cmd_vy = 0.0; cmd_omega = 0.0;
    motors_enabled = false;
    last_command_time = millis();
    PiSerial.println("ACK,ESTOP");
  }
  else if (cmd.equals("ENABLE")) {
    Serial.println("\n=== MOTORS ENABLED ===");
    motors_enabled = true;
    last_command_time = millis();
    PiSerial.println("ACK,ENABLE");
  }
  else if (cmd.equals("DISABLE")) {
    Serial.println("\n=== MOTORS DISABLED ===");
    stopAllMotors();
    motors_enabled = false;
    last_command_time = millis();
    PiSerial.println("ACK,DISABLE");
  }
  else if (cmd.startsWith("TEST")) {
    // unchanged warnings
    if (cmd.equals("TEST0")) {
      Serial.println("TEST0 not updated for new control loop (still uses setMotorSpeed).");
    } else if (cmd.equals("TEST1")) {
      Serial.println("TEST1 not updated for new control loop (still uses setMotorSpeed).");
    } else if (cmd.equals("TEST2")) {
      Serial.println("TEST2 not updated for new control loop (still uses setMotorSpeed).");
    } else if (cmd.equals("TEST3")) {
      Serial.println("TEST3 not updated for new control loop (still uses setMotorSpeed).");
    } else if (cmd.equals("TESTALL")) {
      Serial.println("TESTALL not updated for new control loop (still uses setMotorSpeed).");
    }
    last_command_time = millis();
  }
  else if (cmd.equals("STATUS")) {
    Serial.println("\n=== SYSTEM STATUS ===");
    Serial.printf("Motors Enabled: %s\n", motors_enabled ? "YES" : "NO");
    Serial.printf("Velocities: vx=%.3f, vy=%.3f, ω=%.3f\n", cmd_vx, cmd_vy, cmd_omega);
    Serial.printf("Motor Speeds (%%): [%.1f, %.1f, %.1f, %.1f]\n",
                  motors[0].speed_pct, motors[1].speed_pct,
                  motors[2].speed_pct, motors[3].speed_pct);
    Serial.println("=====================\n");
  }
  else if (cmd.equals("HELP")) {
    Serial.println("\n=== COMMANDS ===");
    Serial.println("Movement:");
    Serial.println("  FORWARD/BACKWARD/LEFT/RIGHT");
    Serial.println("  ROTLEFT/ROTRIGHT/STOP");
    Serial.println("Advanced:");
    Serial.println("  SET_VXY,vx,vy,w");
    Serial.println("  SET_VXYW,vx,vy,w");
    Serial.println("  SET_VW,v,w");
    Serial.println("System:");
    Serial.println("  ENABLE/DISABLE/ESTOP/STATUS/HELP");
    Serial.println("================\n");
  }
  else {
    Serial.print("Unknown: '");
    Serial.print(cmd);
    Serial.println("'");
    PiSerial.printf("ERROR,UNKNOWN_CMD,%s\n", cmd.c_str());
  }
}

// ============================================================================
// TELEMETRY: TLM2 FORMAT
// ============================================================================

void sendTelemetry() {
  float vx = vx_slew;
  float vy = vy_slew;
  float wz = wz_slew;

  float I_A[4] = {0,0,0,0};
  float Vbatt  = 0.0f;

  uint16_t rawFL = mcp3008_read(CH_FL);
  uint16_t rawFR = mcp3008_read(CH_FR);
  uint16_t rawRL = mcp3008_read(CH_RL);
  uint16_t rawRR = mcp3008_read(CH_RR);
  uint16_t rawVB = mcp3008_read(CH_VBATT);

  float vFL = adcCountsToVolts(rawFL);
  float vFR = adcCountsToVolts(rawFR);
  float vRL = adcCountsToVolts(rawRL);
  float vRR = adcCountsToVolts(rawRR);

  I_A[0] = vFL;
  I_A[1] = vFR;
  I_A[2] = vRL;
  I_A[3] = vRR;

  Vbatt = (float)rawVB * VBATT_PER_COUNT;

  uint32_t nowm = millis();

  PiSerial.print("TLM2,");
  PiSerial.print(nowm);          PiSerial.print(',');
  PiSerial.print(odom_x,3);      PiSerial.print(',');
  PiSerial.print(odom_y,3);      PiSerial.print(',');
  PiSerial.print(odom_theta,3);  PiSerial.print(',');
  PiSerial.print(vx,3);          PiSerial.print(',');
  PiSerial.print(vy,3);          PiSerial.print(',');
  PiSerial.print(wz,3);          PiSerial.print(',');

  for (int i = 0; i < 4; i++) {
    if (i) PiSerial.print(',');
    PiSerial.print(wheelSpd[i],3);
  }
  PiSerial.print(',');

  for (int i = 0; i < 4; i++) {
    if (i) PiSerial.print(',');
    PiSerial.print(I_A[i],3);
  }
  PiSerial.print(',');

  PiSerial.print(Vbatt,3);  PiSerial.print(',');
  PiSerial.println((uint32_t)faultsMask);
}

// ============================================================================
// SETUP
// ============================================================================

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n\n========================================");
  Serial.println("ESP32-S3 MECANUM Rover Controller (DRV8874 + Encoders + MCP3008)");
  Serial.println("========================================");
  Serial.printf("ESP32 Chip: %s\n", ESP.getChipModel());
  Serial.printf("CPU Frequency: %d MHz\n", ESP.getCpuFreqMHz());
  Serial.printf("Free Heap: %d bytes\n\n", ESP.getFreeHeap());

  Serial.println("Initializing UART1 for Pi communication...");
  PiSerial.begin(UART_BAUD, SERIAL_8N1, UART_RX, UART_TX);
  Serial.printf("  RX: GPIO%d\n", UART_RX);
  Serial.printf("  TX: GPIO%d\n", UART_TX);
  Serial.printf("  Baud: %d\n", UART_BAUD);
  Serial.println("  UART initialized OK\n");

  pinMode(NSLEEP_PIN, OUTPUT);
  digitalWrite(NSLEEP_PIN, LOW);   // keep drivers asleep while we init
  pinMode(NFAULT_PIN, INPUT_PULLUP);

  Serial.println("Initializing DRV8874 motors...");
  setupPWM();
  Serial.println("  Motors initialized OK\n");

  Serial.println("Initializing encoders (PCNT)...");
  initEncoders();
  Serial.println("  Encoder init OK\n");

  Serial.println("Initializing MCP3008 ADC...");
  pinMode(ADC_CS, OUTPUT);
  digitalWrite(ADC_CS, HIGH);
  SPI.begin(ADC_SCLK, ADC_MISO, ADC_MOSI, ADC_CS);
  Serial.println("  ADC init OK\n");

  delay(5);
  digitalWrite(NSLEEP_PIN, HIGH);

  stopAllMotors();

  Serial.println("========================================");
  Serial.println("SYSTEM READY");
  Serial.println("========================================\n");

  last_command_time   = millis();
  last_telemetry_time = millis();

  PiSerial.println("READY");
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
  static String serial1_buffer = "";  // from Pi
  static String usb_buffer     = "";  // from Serial Monitor

  while (PiSerial.available()) {
    char c = PiSerial.read();
    if (c == '\n') {
      processCommand(serial1_buffer);
      serial1_buffer = "";
    } else if (c != '\r') {
      serial1_buffer += c;
    }
  }

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      Serial.print(">>> Received: ");
      Serial.println(usb_buffer);
      processCommand(usb_buffer);
      usb_buffer = "";
    } else if (c != '\r') {
      usb_buffer += c;
    }
  }

  if (millis() - last_command_time > WATCHDOG_TIMEOUT_MS) {
    cmd_vx = 0.0f;
    cmd_vy = 0.0f;
    cmd_omega = 0.0f;
  }

  static uint32_t t_ctrl_us = micros();
  uint32_t now_us = micros();
  const uint32_t CTRL_PERIOD_US = (uint32_t)(1e6 / CTRL_HZ);

  if (now_us - t_ctrl_us >= CTRL_PERIOD_US) {
    float dt = (now_us - t_ctrl_us) * 1e-6f;
    t_ctrl_us += CTRL_PERIOD_US;
    if (now_us - t_ctrl_us > CTRL_PERIOD_US) {
      t_ctrl_us = now_us;
    }

    // ---- NEW: log nFAULT only, do NOT stop motors ----
  static bool lastFaultLow = false;
  bool isLow = (digitalRead(NFAULT_PIN) == LOW);

  if (isLow) {
    faultsMask = 0x0F;        // mark all motors as faulted in telemetry
  } else {
    faultsMask = 0x00;
  }

  if (isLow && !lastFaultLow) {
    Serial.println("[FAULT] nFAULT went LOW (fault TRIGGERED)");
  } else if (!isLow && lastFaultLow) {
    Serial.println("[FAULT] nFAULT went HIGH (fault CLEARED)");
  }

  lastFaultLow = isLow;
  // NOTE: we do NOT:
  //  - zero PWM
  //  - pulse NSLEEP
  //  - return early
  // control loop continues as normal


    float vx_req = clampf(cmd_vx, -VX_MAX, VX_MAX);
    float vy_req = clampf(cmd_vy, -VY_MAX, VY_MAX);
    float wz_req = clampf(cmd_omega, -WZ_MAX, WZ_MAX);

    vx_slew = slew(vx_req, vx_slew, VX_SLEW, dt);
    vy_slew = slew(vy_req, vy_slew, VY_SLEW, dt);
    wz_slew = slew(wz_req, wz_slew, WZ_SLEW, dt);

    mecanumKinematics(vx_slew, vy_slew, wz_slew);

    for (int i = 0; i < 4; i++) {
      int16_t c = 0;
      pcnt_get_counter_value((pcnt_unit_t)i, &c);
      pcnt_counter_clear((pcnt_unit_t)i);

      float rev = (float)c / (float)TICKS_PER_REV;
      wheelSpd[i] = (rev * 2.0f * PI) / dt;
    }

    const float K_FF = 0.06f;   // duty per rad/s (tune as needed)
    for (int i = 0; i < 4; i++) {
      float u = K_FF * wheelSpdSP[i];
      u = clampf(u, -1.0f, 1.0f);
      wheelDuty[i] = u;
      if (motors_enabled) {
        pwmSetDuty(i, u);
        motors[i].speed_pct = u * 100.0f;
      } else {
        pwmSetDuty(i, 0.0f);
        motors[i].speed_pct = 0.0f;
      }
    }

    odom_theta += wz_slew * dt;
    float c = cosf(odom_theta);
    float s = sinf(odom_theta);
    odom_x += ( c*vx_slew - s*vy_slew ) * dt;
    odom_y += ( s*vx_slew + c*vy_slew ) * dt;
  }

  uint32_t now_ms = millis();
  if (now_ms - last_telemetry_time >= (uint32_t)(1000.0f / TLM_HZ)) {
    last_telemetry_time = now_ms;
    sendTelemetry();
  }

  delay(1);
}
