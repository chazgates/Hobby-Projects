import serial
import math

# QAM Mapping for 4 bits per symbol (16-QAM)
qam_map = {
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
}

def text_to_qam(text):
    """Convert text to QAM symbols."""
    qam_symbols = []
    for char in text:
        char_code = ord(char)  # Get ASCII value
        high_bits = (char_code >> 4) & 0xF
        low_bits = char_code & 0xF
        qam_symbols.extend([qam_map[high_bits], qam_map[low_bits]])
    return qam_symbols

def main():
    ser = serial.Serial('COM1', 38400)  # Replace COM1 with your actual COM port
    print("QAM Transmitter ready. Type your message below:")
    
    while True:
        message = input("Message: ")
        if not message:
            print("Empty message. Exiting.")
            break
        
        qam_symbols = text_to_qam(message)
        for symbol in qam_symbols:
            ser.write(bytes(symbol))  # Send symbol as a pair of bytes (I, Q)
            print(f"Sent QAM symbol: {symbol}")

    ser.close()

if __name__ == "__main__":
    main()
 