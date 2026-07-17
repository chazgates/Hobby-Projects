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

def display_spectrum(matrix, fft_magnitudes, sample_rate, num_samples, debug=False, alpha=1.0):
    """
    Display the FFT spectrum on the LED matrix using logarithmic or blended frequency scaling.
    
    Parameters:
        matrix          : RGBMatrix object
        fft_magnitudes  : numpy array of FFT magnitudes (length = N/2)
        sample_rate     : ADC sampling rate in Hz
        num_samples     : Number of FFT samples (e.g., 1024)
        debug           : If True, prints bin info for each column
        alpha           : Blend factor between linear (0.0) and log (1.0) frequency scaling
    """
    global canvas
    canvas.Clear()

    num_columns = matrix.width  # Total LED columns (e.g., 192)
    freq_resolution = sample_rate / num_samples  # Δf: frequency per FFT bin

    # Frequency range to visualize (you can tweak these)
    f_min = 200       # Starting at 200 Hz
    f_max = 5000      # Max displayable frequency

    # Precompute FFT bin indices for each column using blended log/linear mapping
    bin_indices = []
    for col in range(num_columns):
        linear_freq = f_min + (f_max - f_min) * (col / (num_columns - 1))
        log_freq = f_min * ((f_max / f_min) ** (col / (num_columns - 1)))
        
        # Blend between linear and logarithmic frequency mapping
        blended_freq = (1 - alpha) * linear_freq + alpha * log_freq
        
        # Convert to FFT bin index
        bin_idx = int(blended_freq / freq_resolution)
        bin_idx = min(bin_idx, len(fft_magnitudes) - 1)  # Clamp to valid range
        bin_indices.append(bin_idx)

    # Determine global max for normalization
    max_observed_magnitude = np.max(fft_magnitudes)

    # Loop through each LED matrix column and display corresponding magnitude
    for col, bin_idx in enumerate(bin_indices):
        magnitude = fft_magnitudes[bin_idx]

        # Compute bar height as a fraction of the maximum magnitude
        bar_height = int((magnitude / max_observed_magnitude) * matrix.height * 0.8)

        # Convert magnitude to RGB color using a smooth gradient
        r, g, b = magnitude_to_smooth_color(magnitude, max_observed_magnitude)

        if debug:
            freq = bin_idx * freq_resolution
            print(f"Col {col}: Freq {freq:.1f} Hz | Bin {bin_idx} | Mag {magnitude:.2f} | Bar {bar_height}")

        # Draw vertical bar from bottom up
        for row in range(matrix.height - bar_height, matrix.height):
            matrix.SetPixel(col, row, r, g, b)

    # Refresh display
    matrix.SwapOnVSync(canvas)

# Main loop to process real audio from ADC
def main():
    duration = 0.04  # Frame duration = 40 ms
    sample_rate = RATE  # e.g., 11520 Hz
    alpha = 0.8  # Adjust from 0.0 (linear) to 1.0 (log)

    try:
        while True:
            adc_samples = read_adc_samples(duration, sample_rate)
            fft_magnitudes = compute_fft(adc_samples, n_fft=SAMPLES)
            display_spectrum(matrix, fft_magnitudes, sample_rate, SAMPLES, debug=False, alpha=alpha)
            time.sleep(duration)

    except KeyboardInterrupt:
        print("Exiting...")


if __name__ == "__main__":
    main()