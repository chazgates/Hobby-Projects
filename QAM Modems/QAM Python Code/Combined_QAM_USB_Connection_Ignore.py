import tkinter as tk
from tkinter import scrolledtext
import threading
import serial
import time

# QAM Mapping for 16-QAM
qam_map = {
    0b0000: (-3, -3), 0b0001: (-3, -1), 0b0010: (-3,  1), 0b0011: (-3,  3),
    0b0100: (-1, -3), 0b0101: (-1, -1), 0b0110: (-1,  1), 0b0111: (-1,  3),
    0b1000: ( 1, -3), 0b1001: ( 1, -1), 0b1010: ( 1,  1), 0b1011: ( 1,  3),
    0b1100: ( 3, -3), 0b1101: ( 3, -1), 0b1110: ( 3,  1), 0b1111: ( 3,  3),
}
qam_demod_map = {v: k for k, v in qam_map.items()}

# Serial communication settings
SERIAL_PORT = 'COM1'  # Change to your actual COM port
BAUD_RATE = 38400
SIMULATE_ESP32 = False  # Set to True for debugging without hardware

class MockSerial:
    """Simulates ESP32 responses for debugging when no serial device is present."""
    def __init__(self):
        self.buffer = []

    def write(self, data):
        print(f"[MockSerial] Sent: {data}")
        time.sleep(0.01)
        self.buffer.append(0b1010)  # Example symbol response

    def read(self, size=1):
        if self.buffer:
            return bytes([self.buffer.pop(0)])
        return bytes([255])  # Invalid symbol when no data is available

    def close(self):
        print("[MockSerial] Closed.")

    def is_open(self):
        return True

def text_to_qam(text):
    """Convert text to QAM symbols."""
    qam_symbols = []
    for char in text:
        char_code = ord(char)  # Get ASCII value
        high_bits = (char_code >> 4) & 0xF
        low_bits = char_code & 0xF
        qam_symbols.extend([qam_map[high_bits], qam_map[low_bits]])
    return qam_symbols

def qam_to_text(qam_symbols):
    """Convert QAM symbols back to text."""
    text = []
    for i in range(0, len(qam_symbols), 2):
        high_bits = qam_demod_map.get(qam_symbols[i], 0)
        low_bits = qam_demod_map.get(qam_symbols[i + 1], 0)
        char_code = (high_bits << 4) | low_bits
        text.append(chr(char_code))
    return ''.join(text)

def transmit_message(message, serial_conn):
    """Transmit message as QAM symbols."""
    qam_symbols = text_to_qam(message)
    for symbol in qam_symbols:
        i, q = symbol
        serial_conn.write(bytes([i & 0xFF, q & 0xFF]))
        time.sleep(0.01)  # Simulate baud rate delay

def receive_message(serial_conn, display_callback):
    """Continuously receive QAM symbols and convert them to text."""
    qam_symbols = []
    while True:
        if serial_conn.is_open:
            try:
                i_value = int.from_bytes(serial_conn.read(1), byteorder='little', signed=True)
                q_value = int.from_bytes(serial_conn.read(1), byteorder='little', signed=True)
            except serial.SerialException:
                print("[Error] Serial connection lost.")
                break

            if i_value != 255:  # Valid QAM symbol
                qam_symbols.append((i_value, q_value))

                if len(qam_symbols) % 2 == 0:
                    message = qam_to_text(qam_symbols)
                    display_callback(message)
                    qam_symbols.clear()

def send_button_callback(entry, serial_conn):
    """Send button event handler."""
    message = entry.get()
    if message:
        transmit_message(message, serial_conn)
        entry.delete(0, tk.END)

def update_received_messages(text_widget, message):
    """Update received messages in the text box."""
    text_widget.insert(tk.END, message + "\n")
    text_widget.see(tk.END)

def main():
    global SIMULATE_ESP32

    # Attempt to connect to the ESP32
    serial_conn = None
    try:
        serial_conn = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        print(f"[INFO] Connected to {SERIAL_PORT}")
    except serial.SerialException:
        print(f"[WARNING] No device found at {SERIAL_PORT}, enabling simulation mode.")
        SIMULATE_ESP32 = True
        serial_conn = MockSerial()

    # Set up GUI
    root = tk.Tk()
    root.title("16-QAM Communication")

    # Send Message Frame
    send_frame = tk.Frame(root)
    send_frame.pack(pady=10)

    send_label = tk.Label(send_frame, text="Type your message:")
    send_label.pack(side=tk.LEFT, padx=5)

    send_entry = tk.Entry(send_frame, width=50)
    send_entry.pack(side=tk.LEFT, padx=5)

    send_button = tk.Button(send_frame, text="Send", command=lambda: send_button_callback(send_entry, serial_conn))
    send_button.pack(side=tk.LEFT, padx=5)

    # Received Messages Frame
    received_frame = tk.Frame(root)
    received_frame.pack(pady=10)

    received_label = tk.Label(received_frame, text="Received Messages:")
    received_label.pack(pady=5)

    received_text = scrolledtext.ScrolledText(received_frame, width=60, height=15, state='normal')
    received_text.pack(pady=5)

    # Start a thread for receiving messages
    threading.Thread(target=receive_message, args=(serial_conn, lambda msg: update_received_messages(received_text, msg)), daemon=True).start()

    root.mainloop()
    serial_conn.close()

if __name__ == "__main__":
    main()
