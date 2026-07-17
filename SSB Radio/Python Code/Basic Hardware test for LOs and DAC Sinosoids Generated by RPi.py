import serial
import threading
import queue
import time
import math
import struct
import tkinter as tk
from tkinter import ttk, messagebox


# SETTINGS
SERIAL_PORT = "/dev/ttyUSB0"     # e.g. "/dev/ttyUSB0" on Pi/Linux, "COM3" on Windows
BAUD_RATE = 460800

# Locked streaming parameters
SAMPLE_RATE = 8000
TONE_FREQ_HZ = 2000.0
FRAMES_PER_PACKET = 256
PAYLOAD_BYTES = FRAMES_PER_PACKET * 4

# Packet definitions
SYNC0 = 0x55
SYNC1 = 0xAA
TYPE_RXAUDIO = 0x01
TYPE_TXAUDIO = 0x02

USE_CRC16 = True

DEFAULT_ADF1_MHZ = 988.000
DEFAULT_ADF2_MHZ = 1000.000
DEFAULT_DDS_MHZ  = 26.000

# Auto-reconnect behavior
AUTO_RECONNECT = True
RECONNECT_PERIOD_MS = 1000

# CRC16-CCITT (0x1021) helper
def crc16_ccitt(data: bytes, poly=0x1021, init=0xFFFF) -> int:
    crc = init
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc & 0xFFFF


# Serial helper (thread-safe RX)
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
        """
        Returns (ok, message). Never raises (by design for GUI friendliness).
        """
        with self._state_lock:
            if self.ser and self.ser.is_open:
                return True, f"Already connected to {self.port} @ {self.baud}"

            # clear stop flag before starting thread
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
        # join rx thread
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
                # if the port drops, self.ser.read will often throw or return b""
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
                # Treat as link failure; close and exit RX thread
                self.close()
                break

# Streaming tone generator thread
class ToneStreamer:
    """
    Generates I/Q sin/cos on the host and sends binary packets to ESP32.
    """
    def __init__(self, serw: SerialWorker, log_fn):
        self.serw = serw
        self.log = log_fn
        self._stop = threading.Event()
        self._thread = None
        self._seq = 0

        self._phase = 0.0
        self._phase_inc = 2.0 * math.pi * (TONE_FREQ_HZ / float(SAMPLE_RATE))

    def start(self):
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.5)

    def reset_seq(self):
        self._seq = 0

    def _build_packet(self, payload: bytes) -> bytes:
        hdr = struct.pack("<BBBHH", SYNC0, SYNC1, TYPE_TXAUDIO, self._seq & 0xFFFF, len(payload))
        self._seq = (self._seq + 1) & 0xFFFF

        if USE_CRC16:
            crc_data = hdr[2:] + payload
            crc = crc16_ccitt(crc_data)
            return hdr + payload + struct.pack("<H", crc)
        else:
            return hdr + payload

    def _run(self):
        if not self.serw.is_open():
            self.log("Tone streamer: not started (serial not connected).")
            return

        self.log("Tone streamer started (host generates samples → ESP32 DAC).")
        t_next = time.perf_counter()
        packet_dt = FRAMES_PER_PACKET / float(SAMPLE_RATE)

        while not self._stop.is_set():
            if not self.serw.is_open():
                self.log("Tone streamer stopped (serial disconnected).")
                break

            samples = []
            for _ in range(FRAMES_PER_PACKET):
                s = math.sin(self._phase)
                c = math.cos(self._phase)
                I = int(max(-1.0, min(1.0, s)) * 32767.0)
                Q = int(max(-1.0, min(1.0, c)) * 32767.0)
                samples.append(I)
                samples.append(Q)

                self._phase += self._phase_inc
                if self._phase >= 2.0 * math.pi:
                    self._phase -= 2.0 * math.pi

            payload = struct.pack("<" + "h" * (FRAMES_PER_PACKET * 2), *samples)
            pkt = self._build_packet(payload)

            try:
                self.serw.send_bytes(pkt)
            except Exception as e:
                self.log(f"Tone streamer send error: {e}")
                break

            t_next += packet_dt
            now = time.perf_counter()
            sleep_s = t_next - now
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                if (self._seq % 64) == 0:
                    self.log("Warning: streamer behind real-time (host scheduling jitter).")

        self.log("Tone streamer thread exit.")

# GUI App
class SSBHardwareTestApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("SSB Hardware Test Panel (GUI-safe: runs without ESP32)")

        self.worker = SerialWorker(SERIAL_PORT, BAUD_RATE)
        self.streamer = ToneStreamer(self.worker, self._log)

        # State
        self.adf1_locked = tk.StringVar(value="ADF4350 #1: Unknown")
        self.adf2_locked = tk.StringVar(value="ADF4350 #2: Unknown")

        self.adf1_ce = tk.IntVar(value=1)
        self.adf2_ce = tk.IntVar(value=1)

        self.adf1_mhz = tk.DoubleVar(value=DEFAULT_ADF1_MHZ)
        self.adf2_mhz = tk.DoubleVar(value=DEFAULT_ADF2_MHZ)
        self.dds_mhz  = tk.DoubleVar(value=DEFAULT_DDS_MHZ)

        self.port_var = tk.StringVar(value=SERIAL_PORT)
        self.baud_var = tk.IntVar(value=BAUD_RATE)

        self.conn_state = tk.StringVar(value="DISCONNECTED")
        self.streaming = False

        self._build_ui()

        # Start polling regardless of connection state
        self.root.after(50, self._poll_serial)

        # Optional auto-connect attempt at startup (non-fatal)
        self.root.after(100, self._try_connect_startup)

        # Optional reconnect loop
        if AUTO_RECONNECT:
            self.root.after(RECONNECT_PERIOD_MS, self._reconnect_tick)

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self):
        pad = {"padx": 10, "pady": 6}

        # Connection frame
        conn_frame = ttk.LabelFrame(self.root, text="Connection")
        conn_frame.grid(row=0, column=0, sticky="ew", **pad)
        conn_frame.columnconfigure(1, weight=1)

        ttk.Label(conn_frame, text="Port:").grid(row=0, column=0, sticky="w", **pad)
        ttk.Entry(conn_frame, textvariable=self.port_var, width=18).grid(row=0, column=1, sticky="w", **pad)

        ttk.Label(conn_frame, text="Baud:").grid(row=0, column=2, sticky="w", **pad)
        ttk.Entry(conn_frame, textvariable=self.baud_var, width=10).grid(row=0, column=3, sticky="w", **pad)

        self.conn_badge = ttk.Label(conn_frame, textvariable=self.conn_state, width=14)
        self.conn_badge.grid(row=0, column=4, sticky="e", **pad)

        self.conn_btn = ttk.Button(conn_frame, text="Connect", command=self._toggle_connect)
        self.conn_btn.grid(row=0, column=5, sticky="e", **pad)

        # Lock indicators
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

        # LO controls
        lo_frame = ttk.LabelFrame(self.root, text="Local Oscillators")
        lo_frame.grid(row=2, column=0, sticky="ew", **pad)
        lo_frame.columnconfigure(1, weight=1)
        lo_frame.columnconfigure(3, weight=1)

        ttk.Label(lo_frame, text="ADF1 Frequency (MHz):").grid(row=0, column=0, sticky="w", **pad)
        ttk.Entry(lo_frame, textvariable=self.adf1_mhz, width=12).grid(row=0, column=1, sticky="w", **pad)
        ttk.Checkbutton(lo_frame, text="ADF1 Enable (CE)", variable=self.adf1_ce,
                        command=self._apply_adf1_ce).grid(row=0, column=2, sticky="w", **pad)
        ttk.Button(lo_frame, text="Apply ADF1", command=self._apply_adf1).grid(row=0, column=3, sticky="e", **pad)

        ttk.Label(lo_frame, text="ADF2 Frequency (MHz):").grid(row=1, column=0, sticky="w", **pad)
        ttk.Entry(lo_frame, textvariable=self.adf2_mhz, width=12).grid(row=1, column=1, sticky="w", **pad)
        ttk.Checkbutton(lo_frame, text="ADF2 Enable (CE)", variable=self.adf2_ce,
                        command=self._apply_adf2_ce).grid(row=1, column=2, sticky="w", **pad)
        ttk.Button(lo_frame, text="Apply ADF2", command=self._apply_adf2).grid(row=1, column=3, sticky="e", **pad)

        # DDS
        dds_frame = ttk.LabelFrame(self.root, text="AD9834 DDS")
        dds_frame.grid(row=3, column=0, sticky="ew", **pad)

        ttk.Label(dds_frame, text="DDS Frequency (MHz):").grid(row=0, column=0, sticky="w", **pad)
        ttk.Entry(dds_frame, textvariable=self.dds_mhz, width=12).grid(row=0, column=1, sticky="w", **pad)
        ttk.Button(dds_frame, text="Apply DDS", command=self._apply_dds).grid(row=0, column=2, sticky="e", **pad)

        # Streaming controls
        stream_frame = ttk.LabelFrame(self.root, text="TX Stream Test (Host → ESP32 → DAC)")
        stream_frame.grid(row=4, column=0, sticky="ew", **pad)
        stream_frame.columnconfigure(1, weight=1)

        ttk.Label(stream_frame, text="Streams 2 kHz I/Q (sin/cos) @ 8 kHz to ESP32 as TXAUDIO packets.").grid(
            row=0, column=0, columnspan=3, sticky="w", **pad
        )

        self.stream_btn = ttk.Button(stream_frame, text="Start Stream (MODE=TX)", command=self._toggle_stream)
        self.stream_btn.grid(row=1, column=0, sticky="w", **pad)

        ttk.Button(stream_frame, text="Stop (MODE=IDLE)", command=self._stop_stream).grid(row=1, column=2, sticky="e", **pad)
        ttk.Button(stream_frame, text="Apply ALL", command=self._apply_all).grid(row=1, column=1, sticky="e", **pad)

        # Console
        console_frame = ttk.LabelFrame(self.root, text="Console")
        console_frame.grid(row=5, column=0, sticky="nsew", **pad)
        self.root.rowconfigure(5, weight=1)
        self.root.columnconfigure(0, weight=1)

        self.console = tk.Text(console_frame, height=10, wrap="none")
        self.console.pack(fill="both", expand=True, padx=8, pady=8)

    # Logging / connection
    def _log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        self.console.insert("end", f"[{ts}] {msg}\n")
        self.console.see("end")

    def _set_connected_ui(self, connected: bool):
        self.conn_state.set("CONNECTED" if connected else "DISCONNECTED")
        self.conn_btn.config(text=("Disconnect" if connected else "Connect"))

    def _try_connect_startup(self):
        # Non-fatal: just try once
        self._connect()

    def _toggle_connect(self):
        if self.worker.is_open():
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        # Apply current UI settings
        self.worker.set_port(self.port_var.get().strip())
        try:
            self.worker.set_baud(int(self.baud_var.get()))
        except Exception:
            self._log("Invalid baud rate; using previous value.")
        ok, msg = self.worker.open()
        self._log(msg)
        self._set_connected_ui(ok)

    def _disconnect(self):
        # stop streaming first
        if self.streaming:
            self._stop_stream()
        self.worker.close()
        self._set_connected_ui(False)
        self._log("Disconnected.")

    def _reconnect_tick(self):
        # If disconnected, try to reconnect silently in the background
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
            # reflect disconnect
            self._set_connected_ui(False)

    # Apply LO commands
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

    def _apply_all(self):
        self._apply_adf1_ce()
        self._apply_adf2_ce()
        self._apply_adf1()
        self._apply_adf2()
        self._apply_dds()

    # Streaming controls
    def _toggle_stream(self):
        if not self.streaming:
            if not self.worker.is_open():
                self._log("Cannot stream: not connected to ESP32.")
                return
            self._send("MODE=TX")
            time.sleep(0.05)
            self.streamer.reset_seq()
            self.streamer.start()
            self.streaming = True
            self.stream_btn.config(text="Streaming... (click to stop)")
            self._log("Streaming started.")
        else:
            self._stop_stream()

    def _stop_stream(self):
        if self.streaming:
            self.streamer.stop()
            self.streaming = False
            self.stream_btn.config(text="Start Stream (MODE=TX)")
            self._send("MODE=IDLE")
            self._log("Streaming stopped / MODE=IDLE sent.")

    # Serial receive parsing
    def _poll_serial(self):
        # Update connection badge in case the RX thread detected a disconnect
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
                self._stop_stream()
            except:
                pass
            self.worker.close()
        finally:
            self.root.destroy()

if __name__ == "__main__":
    root = tk.Tk()
    app = SSBHardwareTestApp(root)
    root.mainloop()
