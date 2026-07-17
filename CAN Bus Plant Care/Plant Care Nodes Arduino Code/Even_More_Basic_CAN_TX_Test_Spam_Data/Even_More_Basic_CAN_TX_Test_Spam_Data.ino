/*
  esp32_can_spam_test.ino

  Purpose:
    Continuously transmit dummy CAN frames from an ESP32 + MCP2515 module.

  Library:
    "mcp2515" by autowp

  Hardware:
    ESP32 -> MCP2515 over SPI
    MCP2515 -> CAN transceiver -> CANH/CANL bus
*/

#include <SPI.h>
#include <mcp2515.h>
 
// =============================
// USER SETTINGS
// =============================

#define NODE_ID 5

static const int PIN_CAN_SCK  = 18;
static const int PIN_CAN_MISO = 19;
static const int PIN_CAN_MOSI = 23;
static const int PIN_CAN_CS   = 5;
static const int PIN_CAN_INT  = 27;

#define CAN_BUS_SPEED CAN_125KBPS
#define CAN_CLOCK     MCP_8MHZ

// This CAN ID is arbitrary software-defined test traffic.
static const uint16_t TEST_CAN_ID = 0x500 + NODE_ID;

// Send rate
static const unsigned long SEND_INTERVAL_MS = 250;

// =============================
// GLOBALS
// =============================

MCP2515 canController(PIN_CAN_CS);
struct can_frame txFrame;

uint16_t txCounter = 0;
unsigned long lastSendTime = 0;

// =============================
// SETUP
// =============================

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("ESP32 CAN spam transmit test starting");
  Serial.print("NODE_ID = ");
  Serial.println(NODE_ID);

  Serial.print("Transmit CAN ID = 0x");
  Serial.println(TEST_CAN_ID, HEX);

  pinMode(PIN_CAN_INT, INPUT_PULLUP);

  SPI.begin(PIN_CAN_SCK, PIN_CAN_MISO, PIN_CAN_MOSI, PIN_CAN_CS);

  canController.reset();

  MCP2515::ERROR bitrateResult = canController.setBitrate(CAN_BUS_SPEED, CAN_CLOCK);
  Serial.print("setBitrate result = ");
  Serial.println(bitrateResult == MCP2515::ERROR_OK ? "OK" : "FAIL");

  MCP2515::ERROR modeResult = canController.setNormalMode();
  Serial.print("setNormalMode result = ");
  Serial.println(modeResult == MCP2515::ERROR_OK ? "OK" : "FAIL");

  txFrame.can_id  = TEST_CAN_ID;
  txFrame.can_dlc = 8;

  Serial.println("Setup complete. Spamming CAN frames...");
}

// =============================
// LOOP
// =============================

void loop() {
  unsigned long now = millis();

  if (now - lastSendTime >= SEND_INTERVAL_MS) {
    lastSendTime = now;
    sendDummyFrame();
  }
}

// =============================
// FUNCTIONS
// =============================

void sendDummyFrame() {
  txFrame.data[0] = NODE_ID;
  txFrame.data[1] = 0xAA;
  txFrame.data[2] = lowByte(txCounter);
  txFrame.data[3] = highByte(txCounter);
  txFrame.data[4] = 0x11;
  txFrame.data[5] = 0x22;
  txFrame.data[6] = 0x33;
  txFrame.data[7] = 0x44;

  MCP2515::ERROR err = canController.sendMessage(&txFrame);

  Serial.print("TX ");
  Serial.print(txCounter);
  Serial.print(" ID=0x");
  Serial.print(TEST_CAN_ID, HEX);
  Serial.print(" result=");

  if (err == MCP2515::ERROR_OK) {
    Serial.println("OK");
  } else {
    Serial.print("FAIL, code=");
    Serial.println((int)err);
  }

  txCounter++;
}