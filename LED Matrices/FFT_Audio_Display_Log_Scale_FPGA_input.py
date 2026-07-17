import serial
import time
from rgbmatrix import RGBMatrix, RGBMatrixOptions
import numpy as np

# === Display Setup (same as your working code) ===
options = RGBMatrixOptions()
options.rows = 32
options.cols = 64
options.chain_length = 3
options.parallel = 1
options.hardware_mapping = 'adafruit-hat'
options.brightness = 50
options.disable_hardware_pulsing = True
options.gpio_slowdown = 4

matrix = RGBMatrix(options=options)
canvas = matrix.CreateFrameCanvas()

# === Helper for color mapping ===
def magnitude_to_smooth_color(magnitude, max_magnitude):
    normalized_magnitude = magnitude / max_magnitude
    if normalized_magnitude <= 0.5:
        r = int(255 * (1 - 2 * normalized_magnitude))
        g = int(255 * (2 * normalized_magnitude))
        b = 0
    else:
        r = 0
        g = int(255 * (2 * (1 - normalized_magnitude)))
        b = int(255 * (2 * (normalized_magnitude - 0.5)))
    
    return max(0, min(255, r)), max(0, min(255, g)), max(0, min(255, b))

# === Main Display Function ===
def display_spectrum(matrix, magnitudes, sample_rate=11520, num_samples=1024, alpha=0.8):
    global canvas
    canvas.Clear()

    num_columns = matrix.width
    freq_resolution = sample_rate / num_samples
    f_min = 200
    f_max = 5000

    bin_indices = []
    for col in range(num_columns):
        linear_freq = f_min + (f_max - f_min) * (col / (num_columns - 1))
        log_freq = f_min * ((f_max / f_min) ** (col / (num_columns - 1)))
        blended_freq = (1 - alpha) * linear_freq + alpha * log_freq
        bin_idx = int(blended_freq / freq_resolution)
        bin_idx = min(bin_idx, len(magnitudes) - 1)
        bin_indices.append(bin_idx)

    max_magnitude = max(magnitudes)

    for col, bin_idx in enumerate(bin_indices):
        magnitude = magnitudes[bin_idx]
        bar_height = int((magnitude / max_magnitude) * matrix.height * 0.8)
        r, g, b = magnitude_to_smooth_color(magnitude, max_magnitude)
        for row in range(matrix.height - bar_height, matrix.height):
            matrix.SetPixel(col, row, r, g, b)

    matrix.SwapOnVSync(canvas)

# === UART Reader ===
def read_uart_frames(port="/dev/ttyUSB0", baud=115200):
    try:
        ser = serial.Serial(port, baudrate=baud, timeout=1)
        print(f"Opened {port} at {baud} baud.")
    except serial.SerialException as e:
        print(f"Error opening port: {e}")
        return

    while True:
        try:
            byte = ser.read(1)
            if byte and byte[0] == 0xAA:
                frame = ser.read(194)  # 1 frame ID + 192 bins + 1 footer
                if len(frame) != 194:
                    continue
                frame_id = frame[0]
                fft_bins = list(frame[1:-1])
                footer = frame[-1]

                if footer != 0x55:
                    print("Frame footer mismatch.")
                    continue

                display_spectrum(matrix, fft_bins)
        except KeyboardInterrupt:
            print("Exiting...")
            break
        except Exception as e:
            print(f"Error: {e}")
            continue

if __name__ == "__main__":
    read_uart_frames()
