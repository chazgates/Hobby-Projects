#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

// Replace with your network credentials
const char* ssid = "Cockapoo";           // Your WiFi SSID
const char* password = "Cody2007";       // Your WiFi Password
const char* mqtt_server = "192.168.2.4"; // IP address of your MQTT broker

WiFiClient espClient;
PubSubClient client(espClient);

// GPIO pins for RGB LEDs
const int redPin = 5;    // Pin for Red channel
const int greenPin = 21;  // Pin for Green channel
const int bluePin = 4;    // Pin for Blue channel

String clientId;
String topicPrefix;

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

  // Check if the message is a turn-off command
  if (String(topic).endsWith("turn_off")) {
    // Turn off the lights by setting all colors to zero
    analogWrite(redPin, 0);
    analogWrite(greenPin, 0);
    analogWrite(bluePin, 0);
    Serial.println("Lights turned off");
    return;
  }

  // If not a turn-off command, parse the RGB values from JSON
  DynamicJsonDocument doc(256);
  DeserializationError error = deserializeJson(doc, msg);
  if (error) {
    Serial.print("deserializeJson() failed: ");
    Serial.println(error.c_str());
    return;
  }

  // Extract RGB values
  int red = doc["red"] | 0;
  int green = doc["green"] | 0;
  int blue = doc["blue"] | 0;

  // Apply the RGB values to the LEDs
  analogWrite(redPin, red);
  analogWrite(greenPin, green);
  analogWrite(bluePin, blue);

  Serial.printf("Set color to R:%d G:%d B:%d\n", red, green, blue);
}

void reconnect() {
  while (!client.connected()) {
    Serial.print("Attempting MQTT connection...");

    if (client.connect(clientId.c_str())) {  // Use the generated clientId
      Serial.println("connected");

      // Subscribe to topics using the generated topicPrefix
      client.subscribe((topicPrefix + "rgb/set_color").c_str());
      Serial.print("Subscribed to topic: ");
      Serial.println(topicPrefix + "rgb/set_color");
      
      client.subscribe((topicPrefix + "rgb/turn_off").c_str());
      Serial.print("Subscribed to topic: ");
      Serial.println(topicPrefix + "rgb/turn_off");
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      Serial.println(" try again in 5 seconds");
      delay(5000);  // Delay before attempting to reconnect
    }
  }
}

void setup() {
  pinMode(redPin, OUTPUT);
  pinMode(greenPin, OUTPUT);
  pinMode(bluePin, OUTPUT);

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
}
