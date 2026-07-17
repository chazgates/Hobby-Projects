import numpy as np
import os
# from gpiozero import MCP3008  # Commented out since we're not using the MCP3008 for now
from rgbmatrix import RGBMatrix, RGBMatrixOptions, graphics
import time
# from gpiozero.pins.lgpio import LGPIOFactory  # Keeping lgpio for GPIO management

# Set the pin factory to lgpio to avoid /dev/mem issues (if needed in the future)
# Device.pin_factory = LGPIOFactory()

# Configuration for the LED matrix
options = RGBMatrixOptions()
options.rows = 32
options.cols = 64
options.chain_length = 3  # 3 panels in series
options.parallel = 1
options.hardware_mapping = 'adafruit-hat'
options.brightness = 50
options.disable_hardware_pulsing = True
options.gpio_slowdown = 4  # Slowed down for stability

matrix = RGBMatrix(options=options)
canvas = matrix.CreateFrameCanvas()

# FFT parameters
SAMPLES = 1024
RATE = 44100  # Sample rate (simulated)
MAX_MAGNITUDE = 100000  # Placeholder for magnitude normalization

# The MCP3008 ADC function is commented out for now
# Read real-time data from ADC (channel 0)
# def read_adc_samples(duration, sample_rate):
#     sample_count = int(duration * sample_rate)
#     samples = []
#     for _ in range(sample_count):
#         # Read scaled value (0.0 to 1.0) from ADC channel 0 and convert to signed int
#         adc_value = int(adc_channel_0.value * 32767)  # Scaled to 16-bit int
#         samples.append(adc_value)
#     return np.array(samples)

# Compute FFT
def compute_fft(data, n_fft=2048):
    fft_vals = np.fft.fft(data, n=n_fft)
    fft_magnitudes = np.abs(fft_vals[:len(fft_vals) // 2])  # Keep positive frequencies
    return fft_magnitudes

# Convert magnitude to RGB color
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
    
    r = max(0, min(255, r))
    g = max(0, min(255, g))
    b = max(0, min(255, b))

    return r, g, b

# Display spectrum on the 
def display_spectrum(matrix, fft_magnitudes, sample_rate, num_samples, debug=False):
    global canvas
    canvas.Clear()

    min_freq = 30      # Start frequency at 30 Hz
    max_freq = 5760    # End frequency at 5760 Hz
    num_columns = matrix.width  # 192 columns in total for 3 displays
    freq_resolution = sample_rate / num_samples

    # Get the maximum magnitude observed in this FFT frame
    max_observed_magnitude = np.max(fft_magnitudes)

    # Loop through the columns and map each column to a specific frequency (30 Hz increments)
    for col in range(num_columns):
        freq_for_column = 30 * col + min_freq  # Frequency corresponding to this column
        bin_for_column = int(freq_for_column / freq_resolution)
        
        # Ensure the bin index is within the FFT output range
        if bin_for_column < len(fft_magnitudes):
            magnitude = fft_magnitudes[bin_for_column]
            
            # Dynamically scale the bar height based on the observed maximum magnitude
            bar_height = int((magnitude / max_observed_magnitude) * matrix.height * 0.8)
            r, g, b = magnitude_to_smooth_color(magnitude, max_observed_magnitude)
            
            if debug:
                print(f"Column {col + 1}: Frequency {freq_for_column} Hz, Magnitude {magnitude}, Bar Height {bar_height}, Color (R,G,B): ({r},{g},{b})")

            # Draw the vertical bar
            for row in range(matrix.height - bar_height, matrix.height):
                matrix.SetPixel(col, row, r, g, b)

    matrix.SwapOnVSync(canvas)

# Main loop to process real audio from ADC
def main():
    duration = 0.2  # Duration for each FFT frame
    sample_rate = RATE  # Using RATE = 44100

    try:
        while True:  # Infinite loop to continuously process audio input
            
            # Commented out the ADC sampling part
            # adc_samples = read_adc_samples(duration, sample_rate)

            # For now, we can just simulate some dummy data for FFT to continue testing
            dummy_data = np.random.randn(SAMPLES)  # Simulating random data
            
            # Perform FFT on the dummy data (with zero-padding for higher resolution)
            fft_magnitudes = compute_fft(dummy_data, n_fft=2048)

            # Display the FFT spectrum on the matrix
            display_spectrum(matrix, fft_magnitudes, sample_rate, SAMPLES, debug=False)

            # Short delay between frames
            time.sleep(duration)
            
    except KeyboardInterrupt:
        print("Exiting...")

if __name__ == "__main__":
    main()
