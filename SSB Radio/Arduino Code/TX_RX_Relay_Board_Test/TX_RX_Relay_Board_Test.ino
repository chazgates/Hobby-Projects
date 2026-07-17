#define RF_RELAY_PIN 33

void setup() {
  pinMode(RF_RELAY_PIN, OUTPUT);
  digitalWrite(RF_RELAY_PIN, LOW);   // Start in RX
}

void loop() {
  digitalWrite(RF_RELAY_PIN, HIGH);  // TX
  delay(3000);

  digitalWrite(RF_RELAY_PIN, LOW);   // RX
  delay(3000);
}
