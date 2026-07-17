#include <WiFi.h>

const int WATER_LEVEL_PIN = 25;  // ADC2_CH8, Wi-Fi must be off
const int LIGHT_PIN       = 33;  // ADC1_CH5
const int PUMP_PWM_PIN    = 32;

const int PWM_FREQ = 1000;
const int PWM_RES_BITS = 8;
const int PUMP_75_PERCENT = 192;

void setup() {
  Serial.begin(115200);
  delay(1000);

  WiFi.mode(WIFI_OFF);
  btStop();

  analogReadResolution(12);

  // New ESP32 Arduino core style
  ledcAttach(PUMP_PWM_PIN, PWM_FREQ, PWM_RES_BITS);
  ledcWrite(PUMP_PWM_PIN, 0);

  Serial.println("Plant watering node test starting...");
} 

void loop() {
  int waterAdc = analogRead(WATER_LEVEL_PIN);
  int lightAdc = analogRead(LIGHT_PIN);

  Serial.print("Water ADC: ");
  Serial.print(waterAdc);
  Serial.print("   Light ADC: ");
  Serial.println(lightAdc);

  Serial.println("Pump ON at 75% PWM for 3 seconds");
  ledcWrite(PUMP_PWM_PIN, PUMP_75_PERCENT);
  delay(3000);

  Serial.println("Pump OFF for 2 seconds");
  ledcWrite(PUMP_PWM_PIN, 0);
  delay(2000);
}