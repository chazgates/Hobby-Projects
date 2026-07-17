import sys
import threading
import time
import argparse

import serial
import serial.tools.list_ports


def find_heltec_port():
    """
    Try to auto-detect the COM port for the Heltec (CP210x) device.
    Returns the port name string (e.g. 'COM3') or None if not found / ambiguous.
    """
    candidates = []
    for p in serial.tools.list_ports.comports():
        desc = (p.description or "").lower()
        manu = (p.manufacturer or "").lower()
        hwid = (p.hwid or "").lower()

        # Heuristics: look for CP210x / Silicon Labs / Heltec in description or manufacturer
        if ("cp210" in desc or "cp210" in hwid or
            "silicon labs" in manu or
            "heltec" in desc or "heltec" in manu):
            candidates.append(p)

    if len(candidates) == 1:
        return candidates[0].device
    else:
        return None


def list_ports():
    """Print all available serial ports."""
    print("Available serial ports:")
    for p in serial.tools.list_ports.comports():
        print(f"  - {p.device}: {p.description} (manufacturer={p.manufacturer}, hwid={p.hwid})")
    print()


def reader_thread(ser: serial.Serial, stop_event: threading.Event):
    """Background thread: reads from serial and prints received lines."""
    # Use a small timeout, then loop while not stop_event
    ser.timeout = 0.1

    buffer = b""
    while not stop_event.is_set():
        try:
            data = ser.read(256)
        except serial.SerialException as e:
            print(f"\n[ERROR] Serial read failed: {e}")
            break

        if data:
            buffer += data
            # Split on newline; keep last partial in buffer
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                # Strip \r if present
                line = line.rstrip(b"\r")

                # Decode as UTF-8 with replacement to avoid crashes on bad bytes
                try:
                    text = line.decode("utf-8", errors="replace")
                except Exception:
                    text = repr(line)

                # Timestamped output
                ts = time.strftime("%H:%M:%S")
                print(f"[{ts}] RX: {text}")
        else:
            # No data, small sleep to avoid busy loop
            time.sleep(0.01)


def main():
    parser = argparse.ArgumentParser(
        description="Heltec LoRa 32 V2 USB <-> LoRa Text Bridge CLI"
    )
    parser.add_argument(
        "--port",
        help="Serial port to use (e.g. COM3). If omitted, attempt auto-detect."
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="Baud rate (default: 115200)"
    )

    args = parser.parse_args()

    port = args.port
    if port is None:
        print("[INFO] Attempting to auto-detect Heltec (CP210x) serial port...")
        port = find_heltec_port()
        if port:
            print(f"[INFO] Auto-detected port: {port}")
        else:
            print("[WARN] Could not auto-detect a unique Heltec port.")
            list_ports()
            user_port = input("Enter serial port (e.g. COM3): ").strip()
            if not user_port:
                print("[ERROR] No port specified. Exiting.")
                sys.exit(1)
            port = user_port

    # Try to open the port
    try:
        ser = serial.Serial(port, args.baud, timeout=0.1)
    except serial.SerialException as e:
        print(f"[ERROR] Failed to open serial port '{port}': {e}")
        list_ports()
        sys.exit(1)

    print()
    print("============================================================")
    print(" Heltec LoRa 32 V2 USB <-> LoRa Text Bridge CLI")
    print("------------------------------------------------------------")
    print(f" Connected to: {port} at {args.baud} baud")
    print(" Type lines and press Enter to send them over LoRa.")
    print(" Press Ctrl+C to exit.")
    print("============================================================")
    print()

    stop_event = threading.Event()
    t = threading.Thread(target=reader_thread, args=(ser, stop_event), daemon=True)
    t.start()

    try:
        while True:
            # Read user input from stdin (blocking)
            line = input("> ")
            # If the user just presses Enter, we can either ignore or send empty
            if line.strip() == "":
                continue

            # Send line with newline terminator to match Arduino sketch
            to_send = (line + "\n").encode("utf-8")
            try:
                ser.write(to_send)
            except serial.SerialException as e:
                print(f"[ERROR] Serial write failed: {e}")
                break
    except KeyboardInterrupt:
        print("\n[INFO] Exiting on Ctrl+C...")
    finally:
        stop_event.set()
        t.join(timeout=1.0)
        try:
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
