#!/usr/bin/env python3
import time
import math
import numpy as np

from gpiozero import MCP3008

# rgbmatrix (hzeller) library
from rgbmatrix import RGBMatrix, RGBMatrixOptions, graphics

# MCP3008 channels used
CH_A = 0
CH_B = 1

# FFT / sampling
FFT_SIZE = 1024                 # Must be power of 2
TARGET_FPS = 25                 # Display refresh rate target (frames/sec)
SAMPLE_RATE_HZ = 11500          # Approx effective sample rate (best-effort timing)

# Display geometry (3 panels of 64x32)
DISPLAY_W = 192
DISPLAY_H = 32

# Spectrum shaping
NOISE_FLOOR = 0.0               # You can raise this slightly if needed (e.g. 0.01)
GAIN = 8.0                      # Overall gain applied after FFT magnitude
SMOOTH_ALPHA = 0.60             # 0..1 (higher = smoother, slower response)
PEAK_HOLD_DECAY = 0.90          # 0..1 (higher = peaks last longer)

# Frequency range to show (optional)
MIN_FREQ_HZ = 20
MAX_FREQ_HZ = 10000

# If True, removes DC offset each frame by subtracting mean
REMOVE_DC = True

# If True, uses a Hann window (recommended)
USE_HANN = True

# Timing
FRAME_PERIOD = 1.0 / TARGET_FPS

def create_matrix() -> RGBMatrix:
    options = RGBMatrixOptions()
    options.rows = 32
    options.cols = 64
    options.chain_length = 3
    options.parallel = 1
    options.hardware_mapping = "adafruit-hat"  # common for Adafruit RGB Matrix HAT

    # These vary by setup; keep them conservative:
    options.brightness = 60
    options.gpio_slowdown = 2
    options.pwm_bits = 11

    return RGBMatrix(options=options)

def build_fft_bin_mapping(sample_rate: float, fft_size: int, width: int,
                          fmin: float, fmax: float):
    """
    Returns a list of (start_bin, end_bin) for each column.
    Uses log spacing in frequency, mapped to FFT bins.
    """
    # FFT bin frequencies (rfft => bins 0..N/2)
    nyq = sample_rate / 2.0
    fmin = max(1.0, fmin)
    fmax = min(nyq, fmax)

    # log-spaced frequency edges for columns
    edges = np.logspace(np.log10(fmin), np.log10(fmax), num=width + 1)

    bin_edges = np.clip(np.floor(edges * fft_size / sample_rate).astype(int), 0, fft_size // 2)

    mapping = []
    for i in range(width):
        a = int(bin_edges[i])
        b = int(bin_edges[i + 1])
        if b <= a:
            b = a + 1
        b = min(b, fft_size // 2)
        mapping.append((a, b))
    return mapping

def spectrum_from_rfft(rfft_vals: np.ndarray,
                       mapping, gain: float, noise_floor: float) -> np.ndarray:
    """
    Convert rFFT complex values to a per-column magnitude (0..1-ish).
    """
    mags = np.abs(rfft_vals)

    # Avoid DC dominating
    mags[0] = 0.0

    col = np.zeros(len(mapping), dtype=np.float32)
    for i, (a, b) in enumerate(mapping):
        # Average magnitude in that band
        band = mags[a:b]
        if band.size:
            v = float(np.mean(band))
        else:
            v = 0.0

        # Apply noise floor + gain
        v = max(0.0, v - noise_floor) * gain
        col[i] = v

    # Normalize to a reasonable range. For a visualizer we can compress with log.
    # Use log1p to reduce huge peaks.
    col = np.log1p(col)

    # Normalize to 0..1 by dividing by a rolling-ish constant (simple heuristic)
    # You can tune this constant depending on your signal levels.
    norm = 3.0
    col = np.clip(col / norm, 0.0, 1.0)

    return col

def draw_bars(canvas, heights, peaks):
    canvas.Clear()

    # Simple color scheme: low -> greenish, mid -> yellow, high -> red
    for x in range(DISPLAY_W):
        h = int(heights[x] * (DISPLAY_H - 1))
        p = int(peaks[x] * (DISPLAY_H - 1))

        # Bar
        for y in range(DISPLAY_H - 1, DISPLAY_H - 1 - h, -1):
            # gradient based on y level
            level = (DISPLAY_H - 1 - y) / max(1, (DISPLAY_H - 1))
            if level < 0.55:
                r, g, b = 0, 255, 0
            elif level < 0.80:
                r, g, b = 255, 180, 0
            else:
                r, g, b = 255, 0, 0
            canvas.SetPixel(x, y, r, g, b)

        # Peak indicator (white dot)
        if 0 <= p < DISPLAY_H:
            canvas.SetPixel(x, DISPLAY_H - 1 - p, 255, 255, 255)

# Sampling: dual channel average
def read_dual_avg_block(adc_a: MCP3008, adc_b: MCP3008,
                        n: int,
                        sample_rate: float) -> np.ndarray:
    """
    Read n samples from two channels and return average waveform (float32).
    Uses best-effort timing for sample_rate.
    """
    # gpiozero MCP3008 returns normalized 0..1
    # Convert to centered [-0.5..+0.5] then average.
    dt = 1.0 / sample_rate
    t_next = time.perf_counter()

    out = np.empty(n, dtype=np.float32)
    for i in range(n):
        # Read sequentially; time skew is tiny at these rates
        a = adc_a.value
        b = adc_b.value
        avg = 0.5 * (a + b)

        # center around 0 for FFT
        out[i] = avg - 0.5

        # crude timing control
        t_next += dt
        while True:
            now = time.perf_counter()
            if now >= t_next:
                break

    return out

def main():
    # ADC objects
    adc0 = MCP3008(channel=CH_A)
    adc1 = MCP3008(channel=CH_B)

    # Window
    window = np.hanning(FFT_SIZE).astype(np.float32) if USE_HANN else np.ones(FFT_SIZE, dtype=np.float32)

    # Mapping from FFT bins to display columns
    mapping = build_fft_bin_mapping(SAMPLE_RATE_HZ, FFT_SIZE, DISPLAY_W, MIN_FREQ_HZ, MAX_FREQ_HZ)

    # Matrix
    matrix = create_matrix()
    canvas = matrix.CreateFrameCanvas()

    # Smoothing / peaks
    smoothed = np.zeros(DISPLAY_W, dtype=np.float32)
    peaks = np.zeros(DISPLAY_W, dtype=np.float32)

    print("Starting dual-channel averaged FFT display...")
    print(f"Channels: {CH_A} and {CH_B}")
    print(f"FFT_SIZE={FFT_SIZE}, SAMPLE_RATE_HZ={SAMPLE_RATE_HZ}, TARGET_FPS={TARGET_FPS}")
    print("Press Ctrl+C to stop.")

    try:
        while True:
            frame_start = time.perf_counter()

            # 1) Sample
            x = read_dual_avg_block(adc0, adc1, FFT_SIZE, SAMPLE_RATE_HZ)

            # 2) DC removal (helps a lot)
            if REMOVE_DC:
                x = x - np.mean(x)

            # 3) Windowing
            xw = x * window

            # 4) FFT
            X = np.fft.rfft(xw)

            # 5) Make spectrum column magnitudes 0..1
            cols = spectrum_from_rfft(X, mapping, GAIN, NOISE_FLOOR)

            # 6) Smooth + peak hold
            smoothed[:] = SMOOTH_ALPHA * smoothed + (1.0 - SMOOTH_ALPHA) * cols
            peaks[:] = np.maximum(peaks * PEAK_HOLD_DECAY, smoothed)

            # 7) Draw
            draw_bars(canvas, smoothed, peaks)
            canvas = matrix.SwapOnVSync(canvas)

            # 8) Maintain FPS budget (best effort)
            elapsed = time.perf_counter() - frame_start
            if elapsed < FRAME_PERIOD:
                time.sleep(FRAME_PERIOD - elapsed)

    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        # Clear display on exit
        try:
            canvas.Clear()
            matrix.SwapOnVSync(canvas)
        except Exception:
            pass


if __name__ == "__main__":
    main()
