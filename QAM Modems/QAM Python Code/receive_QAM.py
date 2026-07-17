import serial
import math

# Reverse QAM mapping
qam_demod_map = {v: k for k, v in {
    0b0000: (-3, -3),
    0b0001: (-3, -1),
    0b0010: (-3,  1),
    0b0011: (-3,  3),
    0b0100: (-1, -3),
    0b0101: (-1, -1),
    0b0110: (-1,  1),
    0b0111: (-1,  3),
    0b1000: ( 1, -3),
    0b1001: ( 1, -1),
    0b1010: ( 1,  1),
    0b1011: ( 1,  3),
    0b1100: ( 3, -3),
    0b1101: ( 3, -1),
    0b1110: ( 3,  1),
    0b1111: ( 3,  3),
}.items()}

def qam_to_text(qam_symbols):
    """Convert QAM symbols back to text."""
    text = []
    for i in range(0, len(qam_symbols), 2):
        high_bits = qam_demod_map[qam_symbols[i]]
        low_bits = qam_demod_map[qam_symbols[i+1]]
        char_code = (high_bits << 4) | low_bits
        text.append(chr(char_code))
    return ''.join(text)

def main():
    ser = serial.Serial('COM1', 38400)  # Replace COM1 with your actual COM port
    print("QAM Receiver ready. Listening for symbols...")

    qam_symbols = []
    try:
        while True:
            # Read two bytes (I and Q values)
            i_value = int.from_bytes(ser.read(1), byteorder='little', signed=True)
            q_value = int.from_bytes(ser.read(1), byteorder='little', signed=True)
            qam_symbols.append((i_value, q_value))
            
            # Decode symbols in pairs
            if len(qam_symbols) % 2 == 0:
                message = qam_to_text(qam_symbols)
                print(f"Received message: {message}")
                qam_symbols.clear()

    except KeyboardInterrupt:
        print("\nReceiver stopped.")
    finally:
        ser.close()

if __name__ == "__main__":
    main()
