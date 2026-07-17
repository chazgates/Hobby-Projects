#include <WiFi.h>
#include <PubSubClient.h>

const char* ssid = "Cockapoo";           // Replace with your WiFi SSID
const char* password = "Cody2007";       // Replace with your WiFi password
const char* mqtt_server = "192.168.2.4"; // IP address of your MQTT broker

WiFiClient espClient;
PubSubClient client(espClient);

// GPIO pins for RGB LEDs
const int redPin = 5;   // Pin for Red channel
const int greenPin = 21; // Pin for Green channel
const int bluePin = 4;   // Pin for Blue channel

String esp_id = "";
String topicPrefix = "";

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

  // Handle color setting based on the topic
  if (String(topic).endsWith("/red")) {
    analogWrite(redPin, msg.toInt());
  } else if (String(topic).endsWith("/green")) {
    analogWrite(greenPin, msg.toInt());
  } else if (String(topic).endsWith("/blue")) {
    analogWrite(bluePin, msg.toInt());
  } else if (String(topic).endsWith("/turn_off")) {
    analogWrite(redPin, 0);
    analogWrite(greenPin, 0);
    analogWrite(bluePin, 0);
  }
}

void reconnect() {
  while (!client.connected()) {
    Serial.print("Attempting MQTT connection...");
    String clientId = "ESP32Client-" + esp_id;

    if (client.connect(clientId.c_str())) {
      Serial.println("connected");
      // Subscribe to topics using the unique topic prefix
      client.subscribe((topicPrefix + "red").c_str());
      client.subscribe((topicPrefix + "green").c_str());
      client.subscribe((topicPrefix + "blue").c_str());
      client.subscribe((topicPrefix + "turn_off").c_str());
      Serial.print("Subscribed to topics with prefix: ");
      Serial.println(topicPrefix);
    } else {
      Serial.print("failed, rc="); 
      Serial.println(" try again in 5 seconds");
      delay(5000);
    }
  }
}

void setup() {
  pinMode(redPin, OUTPUT);
  pinMode(greenPin, OUTPUT);
  pinMode(bluePin, OUTPUT);

  // Get ESP32 MAC address
  esp_id = WiFi.macAddress();
  esp_id.replace(":", ""); // Remove colons for a cleaner ID
  Serial.print("ESP32 ID based on MAC address: ");
  Serial.println(esp_id);

  // Set the unique topic prefix
  topicPrefix = "esp32_" + esp_id + "/rgb/";

  setup_wifi();
  client.setServer(mqtt_server, 1883);
  client.setCallback(callback);
}

void loop() {
  if (!client.connected()) {
    reconnect();
  }
  client.loop();
}
