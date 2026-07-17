import tkinter as tk
from tkinter import scrolledtext, messagebox
import threading
import queue
import serial
import time
from datetime import datetime


SERIAL_PORT = "COM3"
BAUD_RATE = 115200
READ_TIMEOUT_S = 0.2  # keeps thread responsive


def ts() -> str:
    return datetime.now().strftime("%H:%M:%S")


class SerialReader(threading.Thread):
    """
    Background thread: reads lines from serial and pushes them to a queue.
    Does NOT touch tkinter directly (thread-safe).
    """
    def __init__(self, ser: serial.Serial, out_queue: queue.Queue, stop_event: threading.Event):
        super().__init__(daemon=True)
        self.ser = ser
        self.out_queue = out_queue
        self.stop_event = stop_event

    def run(self):
        buffer = bytearray()

        while not self.stop_event.is_set():
            try:
                chunk = self.ser.read(256)
            except serial.SerialException as e:
                self.out_queue.put(("SYSTEM", f"Serial error: {e}"))
                break

            if not chunk:
                continue

            buffer.extend(chunk)

            # Process complete lines (newline-delimited)
            while b"\n" in buffer:
                line, _, rest = buffer.partition(b"\n")
                buffer = bytearray(rest)

                # Strip optional CR and decode
                line = line.rstrip(b"\r")
                if not line:
                    continue

                try:
                    text = line.decode("utf-8", errors="replace")
                except Exception:
                    text = str(line)

                self.out_queue.put(("RX", text))

        self.out_queue.put(("SYSTEM", "Receiver thread stopped."))


class ModemTerminalApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("ESP32 QAM Modem Terminal (USB)")
        self.root.geometry("820x520")

        # Serial
        self.ser = None
        self.stop_event = threading.Event()
        self.msg_queue = queue.Queue()

        # UI
        self._build_ui()

        # Connect immediately on launch
        self._connect_serial()

        # Start queue polling (GUI thread)
        self._poll_queue()

        # Handle close
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self):
        # Top status bar
        self.status_var = tk.StringVar(value="Disconnected")
        status = tk.Label(self.root, textvariable=self.status_var, anchor="w")
        status.pack(fill=tk.X, padx=10, pady=(10, 0))

        # Transcript box
        self.transcript = scrolledtext.ScrolledText(
            self.root,
            width=100,
            height=22,
            state="disabled",
            font=("Consolas", 10)
        )
        self.transcript.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        self.transcript.bind("<FocusIn>", lambda e: self.entry.focus_force())

        # Bottom input row
        bottom = tk.Frame(self.root)
        bottom.pack(fill=tk.X, padx=10, pady=(0, 10))

        self.entry = tk.Entry(bottom, font=("Consolas", 11))
        self.entry.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self.entry.focus_set()

        send_btn = tk.Button(bottom, text="Send", command=self.send_message)
        send_btn.pack(side=tk.LEFT, padx=(8, 0))

        # Bind Enter to send
        self.entry.bind("<Return>", lambda _evt: self.send_message())

        # Optional: Ctrl+L to clear transcript
        self.root.bind("<Control-l>", lambda _evt: self.clear_transcript())

        # Color tags
        self.transcript.tag_config("RX", foreground="")
        self.transcript.tag_config("TX", foreground="")
        self.transcript.tag_config("SYSTEM", foreground="gray")

        self._append_line("SYSTEM", "Type a message and press Enter. Ctrl+L clears the window.")

    def _connect_serial(self):
        self.root.after(200, self.entry.focus_force)
        try:
            self.ser = serial.Serial(
                port=SERIAL_PORT,
                baudrate=BAUD_RATE,
                timeout=READ_TIMEOUT_S,
                write_timeout=1.0
            )
        except serial.SerialException as e:
            messagebox.showerror(
                "Serial connection error",
                f"Could not open {SERIAL_PORT} at {BAUD_RATE} baud.\n\n{e}"
            )
            self.status_var.set(f"Disconnected (failed to open {SERIAL_PORT})")
            return

        self.status_var.set(f"Connected: {SERIAL_PORT} @ {BAUD_RATE}")
        self._append_line("SYSTEM", f"Connected to {SERIAL_PORT} @ {BAUD_RATE}")

        self.reader = SerialReader(self.ser, self.msg_queue, self.stop_event)
        self.reader.start()

    def _append_line(self, kind: str, text: str):
        self.transcript.configure(state="normal")
        prefix = f"[{ts()}] "
        if kind == "TX":
            line = f"{prefix}You: {text}\n"
        elif kind == "RX":
            line = f"{prefix}RX : {text}\n"
        else:
            line = f"{prefix}{text}\n"

        self.transcript.insert(tk.END, line, kind)
        self.transcript.see(tk.END)
        self.transcript.configure(state="disabled")

    def _poll_queue(self):
        # Called on GUI thread periodically
        try:
            while True:
                kind, text = self.msg_queue.get_nowait()
                self._append_line(kind, text)
        except queue.Empty:
            pass

        self.root.after(50, self._poll_queue)

    def send_message(self):
        if not self.ser or not self.ser.is_open:
            self._append_line("SYSTEM", "Not connected to serial.")
            return

        msg = self.entry.get()
        if not msg.strip():
            return

        # Enforce 256-byte maximum at the USB payload level
        data = msg.encode("utf-8", errors="replace")
        if len(data) > 256:
            self._append_line("SYSTEM", f"Message too long ({len(data)} bytes). Max is 256. Not sent.")
            return

        try:
            self.ser.write(data + b"\n")
            self.ser.flush()
        except serial.SerialTimeoutException:
            self._append_line("SYSTEM", "Write timed out.")
            return
        except serial.SerialException as e:
            self._append_line("SYSTEM", f"Serial write error: {e}")
            return

        self._append_line("TX", msg)
        self.entry.delete(0, tk.END)

    def clear_transcript(self):
        self.transcript.configure(state="normal")
        self.transcript.delete("1.0", tk.END)
        self.transcript.configure(state="disabled")
        self._append_line("SYSTEM", "Cleared.")

    def _on_close(self):
        try:
            self.stop_event.set()
        except Exception:
            pass

        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass

        self.root.destroy()


def main():
    root = tk.Tk()
    app = ModemTerminalApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
