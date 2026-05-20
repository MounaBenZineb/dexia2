import argparse
import glob
import re
import time
import threading
import queue

import serial
from serial.tools import list_ports

BAUD_ESP32 = 115200
BAUD_ARDUINO = 9600

PACKET9_RE = re.compile(
    r"^(\d{1,4})\s+(\d{1,4})\s+(\d{1,4})\s+(\d{1,4})\s+(\d{1,4})\s+(\d{1,4})\s+([01])\s+([01])\s+(\d{1,3})$"
)


def pick_first(patterns):
    for pat in patterns:
        hits = sorted(glob.glob(pat))
        if hits:
            return hits[0]
    return None


def autodetect_ports():
    esp32 = pick_first(["/dev/ttyUSB*", "/dev/tty.SLAB*", "/dev/cu.SLAB*"])
    arduino = pick_first(["/dev/ttyACM*", "/dev/tty.usbmodem*"])
    return esp32, arduino


def list_all_ports():
    return [f"{p.device} | {p.description}" for p in list_ports.comports()]


def open_serial(port_name, baud, label):
    try:
        return serial.Serial(port_name.strip(), baud, timeout=0.08)
    except serial.SerialException as exc:
        print(f"[ERR] Cannot open {label} {port_name!r} @ {baud}: {exc}")
        print("Available ports:")
        for row in list_all_ports():
            print(f"  - {row}")
        raise SystemExit(1) from exc


def normalize_packet(raw_line):
    line = raw_line.strip()
    if not line:
        return None

    if line == "RESET":
        return "RESET"

    m = PACKET9_RE.match(line)
    if not m:
        return None

    vals = [int(m.group(i)) for i in range(1, 10)]
    if any(not (0 <= vals[i] <= 4095) for i in range(6)):
        return None
    if not (0 <= vals[8] <= 100):
        return None

    return " ".join(str(v) for v in vals)


def main():
    parser = argparse.ArgumentParser(description="ESP32 manette packet9 -> Arduino bridge")
    parser.add_argument("--esp32-port", default=None, help="ESP32 serial port")
    parser.add_argument("--arduino-port", default=None, help="Arduino serial port")
    parser.add_argument("--verbose", action="store_true", help="Print every forwarded packet")
    args = parser.parse_args()

    auto_esp32, auto_arduino = autodetect_ports()
    esp32_port = args.esp32_port or auto_esp32
    arduino_port = args.arduino_port or auto_arduino

    if not esp32_port or not arduino_port:
        print("[ERR] Auto-detection failed. Use explicit ports.")
        print("Example: python3 robot_bridge.py --esp32-port /dev/ttyUSB0 --arduino-port /dev/ttyACM0")
        print("Detected ports:")
        for row in list_all_ports():
            print(f"  - {row}")
        raise SystemExit(1)

    esp32 = open_serial(esp32_port, BAUD_ESP32, "ESP32")
    arduino = open_serial(arduino_port, BAUD_ARDUINO, "Arduino")
    time.sleep(2.0)

    print(f"[OK] Bridge started: {esp32_port} -> {arduino_port}")
    print("[INFO] Protocol: a1 a2 a3 a4 a5 a6 grip reset spd")

    forwarded = 0
    dropped = 0
    last_stats = time.monotonic()
    stop_event = threading.Event()
    cmd_queue = queue.Queue(maxsize=256)

    def reader_worker():
        nonlocal dropped
        while not stop_event.is_set():
            try:
                if esp32.in_waiting > 0:
                    raw = esp32.readline().decode("utf-8", errors="ignore")
                    packet = normalize_packet(raw)
                    if packet is None:
                        continue
                    try:
                        cmd_queue.put_nowait(packet)
                    except queue.Full:
                        # Drop oldest to keep latency low.
                        try:
                            cmd_queue.get_nowait()
                        except queue.Empty:
                            pass
                        try:
                            cmd_queue.put_nowait(packet)
                        except queue.Full:
                            pass
                        dropped += 1
                else:
                    time.sleep(0.001)
            except Exception:
                time.sleep(0.002)

    def writer_worker():
        nonlocal forwarded
        while not stop_event.is_set():
            try:
                packet = cmd_queue.get(timeout=0.05)
            except queue.Empty:
                continue
            try:
                arduino.write((packet + "\n").encode("utf-8"))
                forwarded += 1
                if args.verbose:
                    print(f"TX {packet}")
            except Exception:
                time.sleep(0.002)

    reader_t = threading.Thread(target=reader_worker, daemon=True)
    writer_t = threading.Thread(target=writer_worker, daemon=True)
    reader_t.start()
    writer_t.start()

    try:
        while True:
            now = time.monotonic()
            if now - last_stats >= 1.0:
                if not args.verbose:
                    qsize = cmd_queue.qsize()
                    print(f"[INFO] forwarded {forwarded} packet/s | dropped {dropped} | q={qsize}")
                forwarded = 0
                dropped = 0
                last_stats = now

            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\n[INFO] Bridge stopped by user.")
    finally:
        stop_event.set()
        reader_t.join(timeout=0.5)
        writer_t.join(timeout=0.5)
        try:
            esp32.close()
        except Exception:
            pass
        try:
            arduino.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()