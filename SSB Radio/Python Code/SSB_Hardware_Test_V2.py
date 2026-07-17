import serial
import threading
import queue
import time
import math
import struct
import tkinter as tk
from tkinter import ttk

# Audio deps
import numpy as np
try:
    import sounddevice as sd
except Exception as e:
    sd = None  # allow GUI to run without audio libs installed

#SETTINGS
SERIAL_PORT = "/dev/ttyUSB0"     # Pi/Linux: /dev/ttyUSB0 ; Windows: COM3
BAUD_RATE = 460800

# Locked streaming parameters (kept for later)
SAMPLE_RATE = 8000
TONE_FREQ_HZ = 2000.0
FRAMES_PER_PACKET = 256

SYNC0 = 0x55
SYNC1 = 0xAA
TYPE_TXAUDIO = 0x02
USE_CRC16 = True

DEFAULT_ADF1_MHZ = 988.000
DEFAULT_ADF2_MHZ = 1000.000

# DDS / LO mapping:
# UI shows desired "Frequency" (2..22 MHz). 
IF_OFFSET_MHZ = 12.0
UI_FREQ_MIN_MHZ = 2.0
UI_FREQ_MAX_MHZ = 22.0
DEFAULT_UI_FREQ_MHZ = 12.0  # user-facing frequency; actual DDS = 24.0 MHz

AUTO_RECONNECT = True
RECONNECT_PERIOD_MS = 1000

# Audio test
AUDIO_SR = 48000          # USB headset rate
MIC_BLOCK = 1024          # frames per callback
MIC_LEVEL_SMOOTH = 0.85   # 0..1, higher = smoother meter
BEEP_FREQ_HZ = 1000.0
BEEP_SECONDS = 1.0

# CRC16-CCITT (0x1021) helper
def crc16_ccitt(data: bytes, poly=0x1021, init=0xFFFF) -> int:
    crc = init
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc & 0xFFFF

# Serial helper
class SerialWorker:
    def __init__(self, port: str, baud: int):
        self.port = port
        self.baud = baud
        self.ser = None
        self.rx_queue = queue.Queue()

        self._stop = threading.Event()
        self._rx_thread = None
        self._tx_lock = threading.Lock()
        self._state_lock = threading.Lock()

    def is_open(self) -> bool:
        with self._state_lock:
            return bool(self.ser and self.ser.is_open)

    def set_port(self, port: str):
        self.port = port

    def set_baud(self, baud: int):
        self.baud = baud

    def open(self) -> (bool, str):
        with self._state_lock:
            if self.ser and self.ser.is_open:
                return True, f"Already connected to {self.port} @ {self.baud}"

            self._stop.clear()
            try:
                self.ser = serial.Serial(self.port, self.baud, timeout=0.2)
            except Exception as e:
                self.ser = None
                return False, f"Failed to open {self.port}: {e}"

            self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
            self._rx_thread.start()

            return True, f"Connected to {self.port} @ {self.baud}"

    def close(self):
        self._stop.set()
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=0.5)
        with self._state_lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except:
                    pass
            self.ser = None

    def send_line(self, line: str):
        if not self.is_open():
            raise RuntimeError("Serial not open.")
        if not line.endswith("\n"):
            line += "\n"
        with self._tx_lock:
            self.ser.write(line.encode("utf-8"))

    def send_bytes(self, blob: bytes):
        if not self.is_open():
            raise RuntimeError("Serial not open.")
        with self._tx_lock:
            self.ser.write(blob)

    def _rx_loop(self):
        buf = b""
        while not self._stop.is_set():
            try:
                with self._state_lock:
                    s = self.ser
                if not s:
                    time.sleep(0.05)
                    continue

                chunk = s.read(256)
                if not chunk:
                    time.sleep(0.01)
                    continue

                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    sline = line.decode("utf-8", errors="replace").strip()
                    if sline:
                        self.rx_queue.put(sline)

            except Exception:
                self.close()
                break

# Audio helper: mic level meter + beep
class AudioTester:
    def __init__(self, log_fn, level_update_fn):
        self.log = log_fn
        self.level_update_fn = level_update_fn

        self._in_stream = None
        self._current_level = 0.0
        self._lock = threading.Lock()

        self.input_device = None
        self.output_device = None

    def available(self) -> bool:
        return sd is not None

    def list_devices(self):
        if not self.available():
            return []
        try:
            devs = sd.query_devices()
            return devs
        except Exception:
            return []

    def start_mic_meter(self, input_device=None):
        if not self.available():
            self.log("Audio not available: install sounddevice + portaudio.")
            return

        self.input_device = input_device

        # Close any existing stream
        self.stop_mic_meter()

        try:
            self._in_stream = sd.InputStream(
                device=self.input_device,
                channels=1,
                samplerate=AUDIO_SR,
                blocksize=MIC_BLOCK,
                callback=self._mic_callback
            )
            self._in_stream.start()
            self.log("Mic meter: started.")
        except Exception as e:
            self._in_stream = None
            self.log(f"Mic meter error: {e}")

    def stop_mic_meter(self):
        try:
            if self._in_stream:
                self._in_stream.stop()
                self._in_stream.close()
        except:
            pass
        self._in_stream = None

    def _mic_callback(self, indata, frames, time_info, status):
        if status:
            # don't spam; ignore unless needed
            pass

        # RMS level (0..~1 typically)
        x = indata[:, 0].astype(np.float32)
        rms = float(np.sqrt(np.mean(x * x) + 1e-12))

        # Smooth it a bit so it looks nice
        with self._lock:
            self._current_level = MIC_LEVEL_SMOOTH * self._current_level + (1.0 - MIC_LEVEL_SMOOTH) * rms
            lvl = self._current_level

        # Push update to GUI (thread-safe: schedule via callback owner)
        self.level_update_fn(lvl)

    def beep_1khz(self, output_device=None):
        if not self.available():
            self.log("Audio not available: install sounddevice + portaudio.")
            return

        self.output_device = output_device

        try:
            t = np.arange(int(AUDIO_SR * BEEP_SECONDS), dtype=np.float32) / float(AUDIO_SR)
            y = 0.2 * np.sin(2.0 * np.pi * BEEP_FREQ_HZ * t)  # 0.2 amplitude: safe-ish
            sd.play(y, samplerate=AUDIO_SR, device=self.output_device, blocking=False)
            self.log("Beep: 1 kHz tone playing in headset.")
        except Exception as e:
            self.log(f"Beep error: {e}")

# GUI App
class SSBHardwareTestAppV2:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("SSB v2 — GUI + TX toggle + USB headset test")

        self.worker = SerialWorker(SERIAL_PORT, BAUD_RATE)

        # Connection vars
        self.port_var = tk.StringVar(value=SERIAL_PORT)
        self.baud_var = tk.IntVar(value=BAUD_RATE)
        self.conn_state = tk.StringVar(value="DISCONNECTED")

        # LO vars
        self.adf1_mhz = tk.DoubleVar(value=DEFAULT_ADF1_MHZ)
        self.adf2_mhz = tk.DoubleVar(value=DEFAULT_ADF2_MHZ)
        self.adf1_ce = tk.IntVar(value=1)
        self.adf2_ce = tk.IntVar(value=1)

        # DDS user-facing freq + slider
        self.ui_freq_mhz = tk.DoubleVar(value=DEFAULT_UI_FREQ_MHZ)

        # Lock indicators
        self.adf1_locked = tk.StringVar(value="ADF4350 #1: Unknown")
        self.adf2_locked = tk.StringVar(value="ADF4350 #2: Unknown")

        # TX state
        self.tx_enabled = tk.BooleanVar(value=False)

        # Audio state
        self.mic_level = 0.0
        self.mic_level_var = tk.DoubleVar(value=0.0)
        self.audio_in_choice = tk.StringVar(value="(default)")
        self.audio_out_choice = tk.StringVar(value="(default)")
        self._device_map_in = {"(default)": None}
        self._device_map_out = {"(default)": None}

        # Build UI
        self._build_ui()

        # Audio tester
        self.audio = AudioTester(self._log, self._mic_level_from_audio_thread)
        self._populate_audio_devices()
        self._start_mic_meter()

        # Poll serial
        self.root.after(50, self._poll_serial)

        # Startup connect attempt (non-fatal)
        self.root.after(150, self._connect)

        # Auto reconnect
        if AUTO_RECONNECT:
            self.root.after(RECONNECT_PERIOD_MS, self._reconnect_tick)

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    #  UI 
    def _build_ui(self):
        pad = {"padx": 10, "pady": 6}

        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(5, weight=1)

        # Top row: Connection + TX toggle on right
        top = ttk.Frame(self.root)
        top.grid(row=0, column=0, sticky="ew", **pad)
        top.columnconfigure(0, weight=1)
        top.columnconfigure(1, weight=0)

        conn_frame = ttk.LabelFrame(top, text="Connection")
        conn_frame.grid(row=0, column=0, sticky="ew")
        conn_frame.columnconfigure(1, weight=1)

        ttk.Label(conn_frame, text="Port:").grid(row=0, column=0, sticky="w", **pad)
        ttk.Entry(conn_frame, textvariable=self.port_var, width=18).grid(row=0, column=1, sticky="w", **pad)
        ttk.Label(conn_frame, text="Baud:").grid(row=0, column=2, sticky="w", **pad)
        ttk.Entry(conn_frame, textvariable=self.baud_var, width=10).grid(row=0, column=3, sticky="w", **pad)

        self.conn_badge = ttk.Label(conn_frame, textvariable=self.conn_state, width=14)
        self.conn_badge.grid(row=0, column=4, sticky="e", **pad)

        self.conn_btn = ttk.Button(conn_frame, text="Connect", command=self._toggle_connect)
        self.conn_btn.grid(row=0, column=5, sticky="e", **pad)

        # TX button on center-right (big toggle)
        tx_frame = ttk.LabelFrame(top, text="Mode")
        tx_frame.grid(row=0, column=1, sticky="e", padx=10)

        self.tx_btn = ttk.Checkbutton(
            tx_frame,
            text="TRANSMIT",
            variable=self.tx_enabled,
            command=self._toggle_tx,
            style="Toggle.TButton"
        )
        self.tx_btn.grid(row=0, column=0, padx=14, pady=14)

        # Create a simple "big" style
        style = ttk.Style()
        style.configure("Toggle.TButton", font=("Arial", 14, "bold"))

        # PLL lock status
        lock_frame = ttk.LabelFrame(self.root, text="PLL Lock Status")
        lock_frame.grid(row=1, column=0, sticky="ew", **pad)
        lock_frame.columnconfigure(1, weight=1)

        self.canvas = tk.Canvas(lock_frame, width=220, height=90)
        self.canvas.grid(row=0, column=0, rowspan=2, **pad)

        self.circle1 = self.canvas.create_oval(20, 20, 80, 80, fill="gray", outline="black", width=2)
        self.circle2 = self.canvas.create_oval(140, 20, 200, 80, fill="gray", outline="black", width=2)
        self.canvas.create_text(50, 10, text="ADF1", font=("Arial", 10))
        self.canvas.create_text(170, 10, text="ADF2", font=("Arial", 10))

        ttk.Label(lock_frame, textvariable=self.adf1_locked, font=("Arial", 12)).grid(row=0, column=1, sticky="w", **pad)
        ttk.Label(lock_frame, textvariable=self.adf2_locked, font=("Arial", 12)).grid(row=1, column=1, sticky="w", **pad)

        # Oscillators + DDS
        osc_frame = ttk.LabelFrame(self.root, text="Oscillators")
        osc_frame.grid(row=2, column=0, sticky="ew", **pad)
        osc_frame.columnconfigure(1, weight=1)
        osc_frame.columnconfigure(3, weight=1)

        ttk.Label(osc_frame, text="ADF1 (MHz):").grid(row=0, column=0, sticky="w", **pad)
        ttk.Entry(osc_frame, textvariable=self.adf1_mhz, width=12).grid(row=0, column=1, sticky="w", **pad)
        ttk.Checkbutton(osc_frame, text="ADF1 CE", variable=self.adf1_ce, command=self._apply_adf1_ce).grid(row=0, column=2, sticky="w", **pad)
        ttk.Button(osc_frame, text="Apply ADF1", command=self._apply_adf1).grid(row=0, column=3, sticky="e", **pad)

        ttk.Label(osc_frame, text="ADF2 (MHz):").grid(row=1, column=0, sticky="w", **pad)
        ttk.Entry(osc_frame, textvariable=self.adf2_mhz, width=12).grid(row=1, column=1, sticky="w", **pad)
        ttk.Checkbutton(osc_frame, text="ADF2 CE", variable=self.adf2_ce, command=self._apply_adf2_ce).grid(row=1, column=2, sticky="w", **pad)
        ttk.Button(osc_frame, text="Apply ADF2", command=self._apply_adf2).grid(row=1, column=3, sticky="e", **pad)

        # DDS: user-facing Frequency with slider
        dds_frame = ttk.LabelFrame(self.root, text=f"Frequency (MHz) — sent to AD9834 as (Frequency + {IF_OFFSET_MHZ:.0f} MHz)")
        dds_frame.grid(row=3, column=0, sticky="ew", **pad)
        dds_frame.columnconfigure(1, weight=1)

        ttk.Label(dds_frame, text="Frequency:").grid(row=0, column=0, sticky="w", **pad)
        self.freq_entry = ttk.Entry(dds_frame, textvariable=self.ui_freq_mhz, width=10)
        self.freq_entry.grid(row=0, column=1, sticky="w", **pad)
        ttk.Button(dds_frame, text="Apply", command=self._apply_dds_from_entry).grid(row=0, column=2, sticky="e", **pad)

        self.freq_slider = ttk.Scale(
            dds_frame,
            from_=UI_FREQ_MIN_MHZ,
            to=UI_FREQ_MAX_MHZ,
            orient="horizontal",
        )
        self.freq_slider.grid(row=1, column=0, columnspan=3, sticky="ew", padx=12, pady=8)
        self.freq_slider.set(self.ui_freq_mhz.get())

        self.dds_actual_label = ttk.Label(dds_frame, text="")
        self.dds_actual_label.grid(row=2, column=0, columnspan=3, sticky="w", padx=12, pady=4)

        # now attach callback after init widgets exist
        self.freq_slider.configure(command=self._on_slider_change)

        self._update_dds_actual_label()


        # Audio test frame
        audio_frame = ttk.LabelFrame(self.root, text="USB Headset Test (Mic meter + 1 kHz tone)")
        audio_frame.grid(row=4, column=0, sticky="ew", **pad)
        audio_frame.columnconfigure(1, weight=1)
        audio_frame.columnconfigure(3, weight=1)

        ttk.Label(audio_frame, text="Input device:").grid(row=0, column=0, sticky="w", **pad)
        self.in_combo = ttk.Combobox(audio_frame, textvariable=self.audio_in_choice, state="readonly", width=40)
        self.in_combo.grid(row=0, column=1, sticky="ew", **pad)
        self.in_combo.bind("<<ComboboxSelected>>", lambda e: self._start_mic_meter())

        ttk.Label(audio_frame, text="Output device:").grid(row=0, column=2, sticky="w", **pad)
        self.out_combo = ttk.Combobox(audio_frame, textvariable=self.audio_out_choice, state="readonly", width=40)
        self.out_combo.grid(row=0, column=3, sticky="ew", **pad)

        ttk.Button(audio_frame, text="Play 1 kHz Tone", command=self._beep).grid(row=1, column=3, sticky="e", **pad)

        # Bottom: console + mic level meter
        bottom = ttk.Frame(self.root)
        bottom.grid(row=5, column=0, sticky="nsew", **pad)
        bottom.columnconfigure(0, weight=1)
        bottom.rowconfigure(0, weight=1)

        console_frame = ttk.LabelFrame(bottom, text="Console")
        console_frame.grid(row=0, column=0, sticky="nsew")
        console_frame.columnconfigure(0, weight=1)
        console_frame.rowconfigure(0, weight=1)

        self.console = tk.Text(console_frame, height=10, wrap="none")
        self.console.grid(row=0, column=0, sticky="nsew", padx=8, pady=8)

        meter_frame = ttk.LabelFrame(bottom, text="Mic Signal Strength")
        meter_frame.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        meter_frame.columnconfigure(0, weight=1)

        self.meter = ttk.Progressbar(meter_frame, orient="horizontal", maximum=1.0, variable=self.mic_level_var)
        self.meter.grid(row=0, column=0, sticky="ew", padx=10, pady=10)

    #  Logging 
    def _log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        self.console.insert("end", f"[{ts}] {msg}\n")
        self.console.see("end")

    #  Connection 
    def _set_connected_ui(self, connected: bool):
        self.conn_state.set("CONNECTED" if connected else "DISCONNECTED")
        self.conn_btn.config(text=("Disconnect" if connected else "Connect"))

    def _toggle_connect(self):
        if self.worker.is_open():
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        self.worker.set_port(self.port_var.get().strip())
        try:
            self.worker.set_baud(int(self.baud_var.get()))
        except:
            pass
        ok, msg = self.worker.open()
        self._log(msg)
        self._set_connected_ui(ok)

    def _disconnect(self):
        self.worker.close()
        self._set_connected_ui(False)
        self._log("Disconnected.")

    def _reconnect_tick(self):
        if not self.worker.is_open():
            self.worker.set_port(self.port_var.get().strip())
            try:
                self.worker.set_baud(int(self.baud_var.get()))
            except:
                pass
            ok, msg = self.worker.open()
            if ok:
                self._log(msg)
                self._set_connected_ui(True)
        self.root.after(RECONNECT_PERIOD_MS, self._reconnect_tick)

    def _send(self, cmd: str):
        if not self.worker.is_open():
            self._log(f"(not sent; disconnected) > {cmd}")
            return
        try:
            self.worker.send_line(cmd)
            self._log(f"> {cmd}")
        except Exception as e:
            self._log(f"Serial send error: {e}")
            self._set_connected_ui(False)

    #  TX toggle 
    def _toggle_tx(self):
        on = bool(self.tx_enabled.get())
        if on:
            self._send("MODE=TX")
            self._log("TX enabled.")
        else:
            # Default to RX mode when not transmitting
            self._send("MODE=RX")
            self._log("TX disabled (RX mode).")

    #  Apply LO commands 
    def _apply_adf1(self):
        mhz = float(self.adf1_mhz.get())
        self._send(f"ADF1={mhz:.3f}")

    def _apply_adf2(self):
        mhz = float(self.adf2_mhz.get())
        self._send(f"ADF2={mhz:.3f}")

    def _apply_adf1_ce(self):
        self._send(f"ADF1CE={int(self.adf1_ce.get())}")

    def _apply_adf2_ce(self):
        self._send(f"ADF2CE={int(self.adf2_ce.get())}")

    #  DDS mapping 
    def _clamp_ui_freq(self, f_mhz: float) -> float:
        return max(UI_FREQ_MIN_MHZ, min(UI_FREQ_MAX_MHZ, f_mhz))

    def _update_dds_actual_label(self):
        ui = self._clamp_ui_freq(float(self.ui_freq_mhz.get()))
        dds = ui + IF_OFFSET_MHZ
        self.dds_actual_label.config(text=f"AD9834 will be set to: {dds:.3f} MHz  (Frequency + {IF_OFFSET_MHZ:.0f} MHz)")

    def _on_slider_change(self, _val):
        # slider callback gives a string
        try:
            v = float(self.freq_slider.get())
        except:
            return
        v = self._clamp_ui_freq(v)
        self.ui_freq_mhz.set(v)
        self._update_dds_actual_label()

    def _apply_dds_from_entry(self):
        try:
            ui = float(self.ui_freq_mhz.get())
        except:
            self._log("Invalid Frequency entry.")
            return

        ui = self._clamp_ui_freq(ui)
        self.ui_freq_mhz.set(ui)
        self.freq_slider.set(ui)

        dds = ui + IF_OFFSET_MHZ
        self._send(f"AD9834={dds:.3f}")
        self._log(f"Frequency set to {ui:.3f} MHz (sent AD9834={dds:.3f}).")
        self._update_dds_actual_label()

    #  Audio: device selection + mic meter 
    def _populate_audio_devices(self):
        if sd is None:
            self._log("Audio: sounddevice not installed. (pip install sounddevice numpy)")
            self.in_combo["values"] = ["(audio unavailable)"]
            self.out_combo["values"] = ["(audio unavailable)"]
            self.audio_in_choice.set("(audio unavailable)")
            self.audio_out_choice.set("(audio unavailable)")
            return

        devs = self.audio.list_devices()
        if not devs:
            self._log("Audio: no devices found.")
            return

        in_vals = ["(default)"]
        out_vals = ["(default)"]

        for i, d in enumerate(devs):
            name = f"{i}: {d['name']}"
            if d.get("max_input_channels", 0) > 0:
                in_vals.append(name)
                self._device_map_in[name] = i
            if d.get("max_output_channels", 0) > 0:
                out_vals.append(name)
                self._device_map_out[name] = i

        self.in_combo["values"] = in_vals
        self.out_combo["values"] = out_vals
        self.audio_in_choice.set("(default)")
        self.audio_out_choice.set("(default)")

    def _start_mic_meter(self):
        if sd is None:
            return
        dev = self._device_map_in.get(self.audio_in_choice.get(), None)
        self.audio.start_mic_meter(input_device=dev)

    def _mic_level_from_audio_thread(self, lvl: float):
        # Called from PortAudio callback thread, must schedule into Tk thread
        # Clamp / scale for meter
        lvl = max(0.0, min(1.0, lvl * 6.0))  # *6 boosts typical headset mic RMS into visible range
        self.root.after(0, lambda: self.mic_level_var.set(lvl))

    def _beep(self):
        if sd is None:
            self._log("Audio: sounddevice not installed.")
            return
        dev = self._device_map_out.get(self.audio_out_choice.get(), None)
        self.audio.beep_1khz(output_device=dev)

    #  Serial receive 
    def _poll_serial(self):
        self._set_connected_ui(self.worker.is_open())

        while True:
            try:
                line = self.worker.rx_queue.get_nowait()
            except queue.Empty:
                break

            self._log(f"< {line}")
            self._handle_status_line(line)

        self.root.after(50, self._poll_serial)

    def _handle_status_line(self, line: str):
        if line.startswith("ADF4350_1_LOCKED="):
            val = line.split("=", 1)[1].strip()
            locked = (val == "1")
            self.adf1_locked.set(f"ADF4350 #1: {'Locked' if locked else 'Unlocked'}")
            self.canvas.itemconfig(self.circle1, fill=("blue" if locked else "gray"))
        elif line.startswith("ADF4350_2_LOCKED="):
            val = line.split("=", 1)[1].strip()
            locked = (val == "1")
            self.adf2_locked.set(f"ADF4350 #2: {'Locked' if locked else 'Unlocked'}")
            self.canvas.itemconfig(self.circle2, fill=("blue" if locked else "gray"))

    def _on_close(self):
        try:
            try:
                self.audio.stop_mic_meter()
            except:
                pass
            self.worker.close()
        finally:
            self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = SSBHardwareTestAppV2(root)
    root.mainloop()
