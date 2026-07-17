from flask import Flask, render_template, request, jsonify
import paho.mqtt.client as mqtt
import logging
import json

app = Flask(__name__)

# Configure logging
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

# MQTT Configuration
mqtt_broker_ip = '192.168.2.4'
mqtt_port = 1883

# Initialize MQTT client with default settings
client = mqtt.Client()

def connect_mqtt():
    try:
        # Connect to the broker once at startup
        client.connect(mqtt_broker_ip, mqtt_port, keepalive=60)
        client.loop_start()  # Use loop_start() to keep it running in the background
        logger.info("Connected to MQTT broker")
       
        # Reconnect automatically if disconnected
        def on_disconnect(client, userdata, rc):
            if rc != 0:
                logger.error("MQTT disconnected. Reconnecting...")
                while not client.is_connected():
                    try:
                        client.reconnect()
                        logger.info("Reconnected to MQTT broker.")
                    except Exception as e:
                        logger.error(f"Reconnect failed: {e}")
                        time.sleep(5)

        client.on_disconnect = on_disconnect

    except Exception as e:
        logger.error(f"Failed to connect to MQTT broker: {e}")

connect_mqtt()

@app.route('/set_color', methods=['POST'])
def set_color():
    data = request.get_json()
    
    # Log received data for debugging
    logger.info(f"Received data: {data}")
    
    if data is None:
        return jsonify({"error": "Invalid JSON format"}), 400

    esp_id = data.get('esp_id')
    
    # Handle the turn-off case first
    if data.get('turn_off'):
        if not esp_id:
            return jsonify({"error": "Missing required data: esp_id"}), 400
        base_topic = f'esp32_{esp_id}/rgb/turn_off'
        try:
            client.publish(base_topic, "off")
            logger.info(f"Published turn off command to {esp_id}")
            return jsonify({"status": "success"}), 200
        except Exception as e:
            logger.error(f"Failed to publish turn off command: {e}")
            return jsonify({"error": f"Failed to turn off light: {str(e)}"}), 500

    # For color setting, check if all RGB values and esp_id are present
    red = data.get('red')
    green = data.get('green')
    blue = data.get('blue')

    if not all([esp_id, red, green, blue]):
        return jsonify({"error": "Missing required data: esp_id, red, green, or blue"}), 400

    # Validate that the RGB values are within the correct range (0-255)
    if not (0 <= red <= 255) or not (0 <= green <= 255) or not (0 <= blue <= 255):
        return jsonify({"error": "RGB values must be between 0 and 255"}), 400

    base_topic = f'esp32_{esp_id}/rgb/set_color'
    payload = {'red': int(red), 'green': int(green), 'blue': int(blue)}

    try:
        client.publish(base_topic, json.dumps(payload))
        logger.info(f"Published color {red}, {green}, {blue} to {esp_id}")
        return jsonify({"status": "success"}), 200
    except Exception as e:
        logger.error(f"Failed to publish color: {e}")
        return jsonify({"error": f"Failed to set color: {str(e)}"}), 500

            
@app.route('/', methods=['GET', 'POST'])
def index():
    if request.method == 'POST':
        action = request.form.get('action')
       
        if 'toggle_lamp' in action:
            lamp_id = action.replace('toggle_lamp_', '')
            topic = f'esp32_{lamp_id}/toggle'
            logger.info(f"Publishing to topic: {topic} with message: 'toggle'")

            try:
                client.publish(topic, "toggle")
                logger.info(f"Successfully published toggle command to {topic}")
            except Exception as e:
                logger.error(f"Failed to publish toggle command: {e}")
                return "Error publishing toggle command", 500
   
    # After POST request, re-render the index.html page to refresh the page content
    return render_template('index.html')

if __name__ == '__main__':
    app.run(host='0.0.0.0', port=5000, debug=True)

