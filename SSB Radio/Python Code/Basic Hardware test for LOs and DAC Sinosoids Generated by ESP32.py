import serial
import threading
import queue
import time
import tkinter as tk
from tkinter import ttk, messagebox

# ----------------------------
# USER SETTINGS
# ----------------------------
SERIAL_PORT = "COM3"      # <-- set this to your ESP32 COM port
BAUD_RATE = 115200

DEFAULT_ADF1_MHZ = 988.000
DEFAULT_ADF2_MHZ = 1000.000
DEFAULT_DDS_MHZ  = 26.000

# ----------------------------
# Serial helper (thread-safe)
# ----------------------------
class SerialWorker:
    def __init__(self, port: str, baud: int):
        self.port = port
        self.baud = baud
        self.ser = None
        self.rx_queue = queue.Queue()
        self._stop = threading.Event()
        self._thread = None

    def open(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.2)
        except Exception as e:
            raise RuntimeError(f"Failed to open {self.port}: {e}")

        self._thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.5)
        if self.ser and self.ser.is_open:
            self.ser.close()

    def send_line(self, line: str):
        if not self.ser or not self.ser.is_open:
            raise RuntimeError("Serial not open.")
        if not line.endswith("\n"):
            line += "\n"
        self.ser.write(line.encode("utf-8"))

    def _rx_loop(self):
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(256) if self.ser else b""
                if not chunk:
                    time.sleep(0.01)
                    continue
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    try:
                        s = line.decode("utf-8", errors="replace").strip()
                        if s:
                            self.rx_queue.put(s)
                    except:
                        pass
            except:
                time.sleep(0.05)

# ----------------------------
# GUI App
# ----------------------------
class SSBHardwareTestApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("SSB Hardware Test Panel (LO + I/Q Tone)")

        # Serial
        self.worker = SerialWorker(SERIAL_PORT, BAUD_RATE)
        try:
            self.worker.open()
        except Exception as e:
            messagebox.showerror("Serial Error", str(e))
            root.destroy()
            return

        # State
        self.adf1_locked = tk.StringVar(value="Unknown")
        self.adf2_locked = tk.StringVar(value="Unknown")
        self.adf1_ce = tk.IntVar(value=1)
        self.adf2_ce = tk.IntVar(value=1)
        self.tone_on = tk.IntVar(value=0)

        self.adf1_mhz = tk.DoubleVar(value=DEFAULT_ADF1_MHZ)
        self.adf2_mhz = tk.DoubleVar(value=DEFAULT_ADF2_MHZ)
        self.dds_mhz  = tk.DoubleVar(value=DEFAULT_DDS_MHZ)

        # Layout
        self._build_ui()

        # Pump serial lines into UI safely
        self.root.after(50, self._poll_serial)

        # Clean shutdown
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        # Initial push (optional)
        self._apply_all()

    def _build_ui(self):
        pad = {"padx": 10, "pady": 6}

        # Top: Lock indicators
        lock_frame = ttk.LabelFrame(self.root, text="PLL Lock Status")
        lock_frame.grid(row=0, column=0, sticky="ew", **pad)
        lock_frame.columnconfigure(1, weight=1)

        self.canvas = tk.Canvas(lock_frame, width=220, height=90)
        self.canvas.grid(row=0, column=0, rowspan=2, **pad)

        self.circle1 = self.canvas.create_oval(20, 20, 80, 80, fill="gray", outline="black", width=2)
        self.circle2 = self.canvas.create_oval(140, 20, 200, 80, fill="gray", outline="black", width=2)
        self.canvas.create_text(50, 10, text="ADF1", font=("Arial", 10))
        self.canvas.create_text(170, 10, text="ADF2", font=("Arial", 10))

        ttk.Label(lock_frame, textvariable=self.adf1_locked, font=("Arial", 12)).grid(row=0, column=1, sticky="w", **pad)
        ttk.Label(lock_frame, textvariable=self.adf2_locked, font=("Arial", 12)).grid(row=1, column=1, sticky="w", **pad)

        # LO Controls
        lo_frame = ttk.LabelFrame(self.root, text="Local Oscillators")
        lo_frame.grid(row=1, column=0, sticky="ew", **pad)
        lo_frame.columnconfigure(1, weight=1)
        lo_frame.columnconfigure(3, weight=1)

        # ADF1
        ttk.Label(lo_frame, text="ADF1 Frequency (MHz):").grid(row=0, column=0, sticky="w", **pad)
        adf1_entry = ttk.Entry(lo_frame, textvariable=self.adf1_mhz, width=12)
        adf1_entry.grid(row=0, column=1, sticky="w", **pad)

        ttk.Checkbutton(lo_frame, text="ADF1 Enable (CE)", variable=self.adf1_ce,
                        command=self._apply_adf1_ce).grid(row=0, column=2, sticky="w", **pad)

        ttk.Button(lo_frame, text="Apply ADF1", command=self._apply_adf1).grid(row=0, column=3, sticky="e", **pad)

        # ADF2
        ttk.Label(lo_frame, text="ADF2 Frequency (MHz):").grid(row=1, column=0, sticky="w", **pad)
        adf2_entry = ttk.Entry(lo_frame, textvariable=self.adf2_mhz, width=12)
        adf2_entry.grid(row=1, column=1, sticky="w", **pad)

        ttk.Checkbutton(lo_frame, text="ADF2 Enable (CE)", variable=self.adf2_ce,
                        command=self._apply_adf2_ce).grid(row=1, column=2, sticky="w", **pad)

        ttk.Button(lo_frame, text="Apply ADF2", command=self._apply_adf2).grid(row=1, column=3, sticky="e", **pad)

        # DDS
        dds_frame = ttk.LabelFrame(self.root, text="AD9834 DDS")
        dds_frame.grid(row=2, column=0, sticky="ew", **pad)
        dds_frame.columnconfigure(1, weight=1)

        ttk.Label(dds_frame, text="DDS Frequency (MHz):").grid(row=0, column=0, sticky="w", **pad)
        ttk.Entry(dds_frame, textvariable=self.dds_mhz, width=12).grid(row=0, column=1, sticky="w", **pad)
        ttk.Button(dds_frame, text="Apply DDS", command=self._apply_dds).grid(row=0, column=2, sticky="e", **pad)

        # I/Q Tone test
        tone_frame = ttk.LabelFrame(self.root, text="I2S DAC Test Tone")
        tone_frame.grid(row=3, column=0, sticky="ew", **pad)
        tone_frame.columnconfigure(1, weight=1)

        ttk.Label(tone_frame, text="Generates 2 kHz I/Q tones (90° apart) on DAC outputs.").grid(
            row=0, column=0, columnspan=3, sticky="w", **pad
        )

        self.tone_btn = ttk.Button(tone_frame, text="Start 2 kHz I/Q Tone", command=self._toggle_tone)
        self.tone_btn.grid(row=1, column=0, sticky="w", **pad)

        ttk.Button(tone_frame, text="Apply ALL", command=self._apply_all).grid(row=1, column=2, sticky="e", **pad)

        # Raw console
        console_frame = ttk.LabelFrame(self.root, text="Serial Console (last lines)")
        console_frame.grid(row=4, column=0, sticky="nsew", **pad)
        self.root.rowconfigure(4, weight=1)
        self.root.columnconfigure(0, weight=1)

        self.console = tk.Text(console_frame, height=10, wrap="none")
        self.console.pack(fill="both", expand=True, padx=8, pady=8)
        self._log(f"Connected to {SERIAL_PORT} @ {BAUD_RATE}")

    # ----------------------------
    # Serial send helpers
    # ----------------------------
    def _send(self, cmd: str):
        try:
            self.worker.send_line(cmd)
            self._log(f"> {cmd}")
        except Exception as e:
            self._log(f"Serial send error: {e}")

    def _log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        self.console.insert("end", f"[{ts}] {msg}\n")
        self.console.see("end")

    # ----------------------------
    # Apply commands
    # ----------------------------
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

    def _apply_dds(self):
        mhz = float(self.dds_mhz.get())
        self._send(f"AD9834={mhz:.3f}")

    def _toggle_tone(self):
        if self.tone_on.get() == 0:
            self.tone_on.set(1)
            self.tone_btn.config(text="Stop I/Q Tone")
            self._send("TONEIQ=ON")
        else:
            self.tone_on.set(0)
            self.tone_btn.config(text="Start 2 kHz I/Q Tone")
            self._send("TONEIQ=OFF")

    def _apply_all(self):
        # Order: enable first, then set freqs (you can swap if your firmware prefers)
        self._apply_adf1_ce()
        self._apply_adf2_ce()
        self._apply_adf1()
        self._apply_adf2()
        self._apply_dds()

    # ----------------------------
    # Serial receive parsing
    # ----------------------------
    def _poll_serial(self):
        # Drain RX queue
        while True:
            try:
                line = self.worker.rx_queue.get_nowait()
            except queue.Empty:
                break

            self._log(f"< {line}")
            self._handle_status_line(line)

        self.root.after(50, self._poll_serial)

    def _handle_status_line(self, line: str):
        # Expected formats:
        # ADF4350_1_LOCKED=0/1
        # ADF4350_2_LOCKED=0/1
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
            # Make sure tone is off
            try:
                self._send("TONEIQ=OFF")
            except:
                pass
            self.worker.close()
        finally:
            self.root.destroy()

# ----------------------------
# Main
# ----------------------------
if __name__ == "__main__":
    root = tk.Tk()
    app = SSBHardwareTestApp(root)
    root.mainloop()
