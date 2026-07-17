#include <SPI.h>

static const int PIN_SCK  = 18;
static const int PIN_MISO = 19;
static const int PIN_MOSI = 23;
static const int PIN_CS   = 5;

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("Raw SPI clock test starting");

  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);

  Serial.println("SPI initialized");
}

void loop() {
  digitalWrite(PIN_CS, LOW);

  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));

  for (int i = 0; i < 64; i++) {
    SPI.transfer(0xAA);
  }

  SPI.endTransaction();

  digitalWrite(PIN_CS, HIGH);

  Serial.println("SPI burst sent");

  delay(500);
}