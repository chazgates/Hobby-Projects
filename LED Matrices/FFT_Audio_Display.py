import numpy as np
import time
from gpiozero import MCP3008, Device
from gpiozero.pins.rpigpio import RPiGPIOFactory
from rgbmatrix import RGBMatrix, RGBMatrixOptions, graphics

# Set the pin factory to use RPiGPIOFactory
Device.pin_factory = RPiGPIOFactory()

# Define reference voltage for ADC (3.3V for this setup)
VREF = 3.3

# Configuration for the LED matrix
options = RGBMatrixOptions()
options.rows = 32
options.cols = 64
options.chain_length = 3  # 3 panels in series
options.parallel = 1
options.hardware_mapping = 'adafruit-hat'
options.brightness = 50
options.disable_hardware_pulsing = True
options.gpio_slowdown = 4

matrix = RGBMatrix(options=options)
canvas = matrix.CreateFrameCanvas()

SAMPLES = 1024  # Number of samples for FFT
RATE = 20480 # Nyquist rate; set sample rate to 11520 Hz for a 5760 Hz maximum frequency

# Initialize MCP3008 with hardware SPI (channel 0)
adc_channel_0 = MCP3008(channel=0, device=0)

# Read real-time data from ADC and remove DC offset
def read_adc_samples(duration, sample_rate):
    sample_count = int(duration * sample_rate)
    samples = []

    for _ in range(sample_count):
        adc_value = adc_channel_0.value * VREF  # Convert to voltage
        samples.append(adc_value)

    samples = np.array(samples)
    
    # Calculate DC offset (mean value)
    dc_offset = np.mean(samples)
    
    # Remove DC offset by subtracting the mean from each sample
    centered_samples = samples - dc_offset
    
    return centered_samples

# Compute FFT
def compute_fft(data, n_fft=1024):
    # Apply a Hanning window to the time-domain data
    window = np.hanning(len(data))
    windowed_data = data * window
    
    # Perform FFT on the windowed data
    fft_vals = np.fft.fft(windowed_data, n=n_fft)
    
    # Return the magnitudes of the positive frequencies
    fft_magnitudes = np.abs(fft_vals[:len(fft_vals) // 2])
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

# Display spectrum on the matrix with linear frequency scaling
def display_spectrum(matrix, fft_magnitudes, sample_rate, num_samples, debug=False):
    global canvas
    canvas.Clear()

    num_columns = matrix.width  # 192 columns in total
    freq_resolution = sample_rate / num_samples  # Frequency resolution per bin

    # Get the maximum magnitude observed in this FFT frame
    max_observed_magnitude = np.max(fft_magnitudes)

    # Start from 200 Hz (skip the first 10 bins)
    start_bin = int(200 / freq_resolution)  # Skip bins for frequencies below 200 Hz
 
    for col in range(num_columns):
        freq_for_column = 200 + col * 20  # Start at 200 Hz, increment by 20 Hz per column
        
        # Calculate which FFT bin corresponds to this column
        bin_for_column = start_bin + col  # Map column to corresponding bin
        
        # Ensure the bin index is within the FFT output range
        if bin_for_column < len(fft_magnitudes):
            magnitude = fft_magnitudes[bin_for_column]

            # Dynamically scale the bar height based on the observed maximum magnitude
            bar_height = int((magnitude / max_observed_magnitude) * matrix.height * 0.8)
            r, g, b = magnitude_to_smooth_color(magnitude, max_observed_magnitude)

            if debug:
                print(f"Column {col + 1}: Frequency {freq_for_column:.2f} Hz, Magnitude {magnitude}, Bar Height {bar_height}, Color (R,G,B): ({r},{g},{b})")

            # Draw the vertical bar
            for row in range(matrix.height - bar_height, matrix.height):
                matrix.SetPixel(col, row, r, g, b)

    matrix.SwapOnVSync(canvas)

# Main loop to process real audio from ADC
def main():
    duration = 0.04  # Duration for each FFT frame
    sample_rate = RATE  # Using RATE = 11520 Hz (Nyquist frequency = 5760 Hz)

    try:
        while True:  # Infinite loop to continuously process audio input
            # Collect real data from ADC channel 0, remove DC offset
            adc_samples = read_adc_samples(duration, sample_rate)

            # Perform FFT on the centered ADC data (after DC offset is removed)
            fft_magnitudes = compute_fft(adc_samples, n_fft=SAMPLES)

            # Display the FFT spectrum on the matrix
            display_spectrum(matrix, fft_magnitudes, sample_rate, SAMPLES, debug=False)

            # Short delay between frames
            time.sleep(duration)
            
    except KeyboardInterrupt:
        print("Exiting...")

if __name__ == "__main__":
    main()
