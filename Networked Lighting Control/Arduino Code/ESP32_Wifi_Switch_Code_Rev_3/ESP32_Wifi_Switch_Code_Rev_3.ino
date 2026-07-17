#include <WiFi.h>
#include <PubSubClient.h>

// Replace with your network credentials
const char* ssid = "Cockapoo";           // Your WiFi SSID
const char* password = "Cody2007";       // Your WiFi Password
const char* mqtt_server = "192.168.2.4"; // IP address of your MQTT broker

WiFiClient espClient;
PubSubClient client(espClient);

String clientId;
String topicPrefix;

// GPIO pin for the lamp
const int lampPin = 21; 
const int overridePin = 4;  

// Variable to keep track of the override state
bool lastOverrideState = HIGH;

void setup_wifi() {                                                                                                                                                             
  delay(10);
  Serial.begin(115200);
  Serial.println();
  Serial.print("Connecting to ");
  Serial.println(ssid);

  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("");
  Serial.println("WiFi connected");
  Serial.println("IP address: ");
  Serial.println(WiFi.localIP());
}

void callback(char* topic, byte* payload, unsigned int length) {
  Serial.print("Message arrived [");
  Serial.print(topic);
  Serial.print("] ");
  
  // Convert payload to String
  String msg = "";
  for (int i = 0; i < length; i++) {
    msg += (char)payload[i];
  }
  Serial.println(msg);

  // Toggle the lamp pin when the correct MQTT message is received
  if (String(topic).endsWith("toggle")) {
    int currentState = digitalRead(lampPin);
    digitalWrite(lampPin, !currentState);
    Serial.println("Lamp toggled");
  }
}

void reconnect() {
  while (!client.connected()) {
    Serial.print("Attempting MQTT connection...");

    if (client.connect(clientId.c_str())) {  // Use the generated clientId
      Serial.println("connected");

      // Subscribe to the toggle topic using the generated topicPrefix
      client.subscribe((topicPrefix + "toggle").c_str());
      Serial.print("Subscribed to topic: ");
      Serial.println(topicPrefix + "toggle");
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      Serial.println(" try again in 5 seconds");
      delay(5000);  // Delay before attempting to reconnect
    }
  }
}

void setup() {
  pinMode(lampPin, OUTPUT);
  pinMode(overridePin, INPUT_PULLUP);  // Set overridePin as input with an internal pull-up resistor

  setup_wifi();

  // Generate clientId based on the MAC address
  clientId = "ESP32Client_" + WiFi.macAddress();
  clientId.replace(":", "");  // Remove colons
  clientId.replace("-", "");  // Remove any hyphens (if present)

  // Generate topicPrefix based on the MAC address
  topicPrefix = "esp32_" + WiFi.macAddress();
  topicPrefix.replace(":", "");  // Remove colons
  topicPrefix = topicPrefix + "/";  // Add trailing slash for topics

  Serial.print("Client ID: ");
  Serial.println(clientId);

  Serial.print("Topic Prefix: ");
  Serial.println(topicPrefix);

  // Initialize MQTT client with the server and callback
  client.setServer(mqtt_server, 1883);
  client.setCallback(callback);

  // Connect to MQTT broker
  reconnect();  // Ensure this happens after the ID and prefix are set
}

void loop() {
  if (!client.connected()) {  // Check if the MQTT client is connected
    reconnect();              // Only attempt to reconnect if disconnected
  }
  client.loop();              // Handle incoming messages and maintain connection

  // Check the state of the override pin
  bool currentOverrideState = digitalRead(overridePin);

  // If the override pin goes LOW, toggle the lamp
  if (currentOverrideState == LOW && lastOverrideState == HIGH) {
    int currentState = digitalRead(lampPin);
    digitalWrite(lampPin, !currentState);
    Serial.println("Lamp toggled by override");
    delay(500);  // Debounce delay
  }

  lastOverrideState = currentOverrideState;
}
