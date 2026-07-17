/*
  esp32_can_node_test.ino

  Hardware:
    ESP32 + MCP2515 CAN module

  Function:
    - waits for ping from Raspberry Pi
    - replies with pong  
    - used only to verify CAN communication

  Library required:
    mcp2515 by autowp
*/

#include <SPI.h>
#include <mcp2515.h>

// =====================================================
// USER CONFIG
// =====================================================

// Unique node number: 1..5
#define NODE_ID 5

// SPI pins for the MCP2515 module
// Change these to match your ESP32 board/pinout
static const int PIN_CAN_SCK  = 18;
static const int PIN_CAN_MISO = 19;
static const int PIN_CAN_MOSI = 23;
static const int PIN_CAN_CS   = 5;
static const int PIN_CAN_INT  = 27;   // not used yet, reserved for later

// CAN bus speed
#define CAN_BUS_SPEED CAN_125KBPS

// MCP2515 crystal frequency
// Common module values: MCP_8MHZ or MCP_16MHZ
#define CAN_CLOCK MCP_8MHZ

// =====================================================
// MESSAGE IDS
// =====================================================

static const uint16_t PING_BASE_ID = 0x100;
static const uint16_t PONG_BASE_ID = 0x180;

static const uint16_t MY_PING_ID = PING_BASE_ID + NODE_ID;
static const uint16_t MY_PONG_ID = PONG_BASE_ID + NODE_ID;

// =====================================================
// GLOBALS
// =====================================================

MCP2515 canController(PIN_CAN_CS);
struct can_frame rxFrame;
struct can_frame txFrame;

uint16_t pingCount = 0;
unsigned long lastAlivePrint = 0;

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println();
  Serial.println("ESP32 MCP2515 CAN node starting");
  Serial.print("NODE_ID = ");
  Serial.println(NODE_ID);

  Serial.print("Expecting ping ID: 0x");
  Serial.println(MY_PING_ID, HEX);

  Serial.print("Replying with pong ID: 0x");
  Serial.println(MY_PONG_ID, HEX);

  pinMode(PIN_CAN_INT, INPUT_PULLUP);

  SPI.begin(PIN_CAN_SCK, PIN_CAN_MISO, PIN_CAN_MOSI, PIN_CAN_CS);

  canController.reset();
  canController.setBitrate(CAN_BUS_SPEED, CAN_CLOCK);
  canController.setNormalMode();

  Serial.println("CAN initialized");
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  if (canController.readMessage(&rxFrame) == MCP2515::ERROR_OK) {
    handleCanMessage(rxFrame);
  }

  if (millis() - lastAlivePrint >= 5000) {
    lastAlivePrint = millis();
    Serial.print("Node ");
    Serial.print(NODE_ID);
    Serial.print(" alive, pingCount=");
    Serial.println(pingCount);
  }
}

// =====================================================
// FUNCTIONS
// =====================================================

void handleCanMessage(const struct can_frame &frame) {
  uint16_t rxId = frame.can_id & 0x7FF;

  if (rxId != MY_PING_ID) {
    return;
  }

  pingCount++;

  Serial.print("Received ping for node ");
  Serial.print(NODE_ID);
  Serial.print(" on ID 0x");
  Serial.println(rxId, HEX);

  sendPong();
}

void sendPong() {
  txFrame.can_id  = MY_PONG_ID;
  txFrame.can_dlc = 4;

  txFrame.data[0] = NODE_ID;
  txFrame.data[1] = 0xAA;
  txFrame.data[2] = lowByte(pingCount);
  txFrame.data[3] = highByte(pingCount);

  MCP2515::ERROR err = canController.sendMessage(&txFrame);

  Serial.print("Sent pong, result=");
  Serial.println(err == MCP2515::ERROR_OK ? "OK" : "FAIL");
}