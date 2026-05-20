"""Serial communication with Arduino for joint commands."""

from __future__ import annotations

import math
import threading
import time
from typing import Callable, Optional

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    serial = None  # type: ignore


def rad_to_deg(rad: float) -> float:
    return rad * 180.0 / math.pi


def format_joint_command_deg(joints_deg: list[float]) -> str:
    """Build command string: J1:90,J2:45,..."""
    parts = [f"J{i + 1}:{round(joints_deg[i], 2)}" for i in range(6)]
    return ",".join(parts)


def format_joint_command_rad(joints_rad: list[float]) -> str:
    deg = [rad_to_deg(j) for j in joints_rad]
    return format_joint_command_deg(deg)


class SerialArduinoBridge:
    """Thread-safe serial bridge to an Arduino servo driver."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._ser: Optional["serial.Serial"] = None
        self._port: Optional[str] = None
        self._baud = 115200
        self._last_error: Optional[str] = None

    @property
    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open

    @property
    def last_error(self) -> Optional[str]:
        return self._last_error

    @property
    def port(self) -> Optional[str]:
        return self._port

    @property
    def baud(self) -> int:
        return int(self._baud)

    @staticmethod
    def list_ports() -> list[str]:
        if serial is None:
            return []
        return [p.device for p in serial.tools.list_ports.comports()]

    def connect(self, port: str, baud: int = 115200) -> bool:
        self.disconnect()
        if serial is None:
            self._last_error = "pyserial is not installed"
            return False
        try:
            self._ser = serial.Serial(port, baud, timeout=0.2)
            self._port = port
            self._baud = baud
            self._last_error = None
            time.sleep(0.1)
            return True
        except Exception as exc:  # pragma: no cover
            self._last_error = str(exc)
            self._ser = None
            return False

    def disconnect(self) -> None:
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
            self._port = None

    def flush_input(self) -> None:
        with self._lock:
            if not self.is_open:
                return
            try:
                assert self._ser is not None
                self._ser.reset_input_buffer()
            except Exception:
                pass

    def send_line(self, line: str, newline: str = "\n") -> bool:
        with self._lock:
            if not self.is_open:
                self._last_error = "Serial port not open"
                return False
            try:
                assert self._ser is not None
                data = (line + newline).encode("ascii", errors="ignore")
                self._ser.write(data)
                try:
                    self._ser.flush()
                except Exception:
                    pass
                self._last_error = None
                return True
            except Exception as exc:  # pragma: no cover
                self._last_error = str(exc)
                return False

    def send_joint_command_rad(self, joints_rad: list[float]) -> bool:
        if len(joints_rad) != 6:
            self._last_error = "Expected 6 joint values"
            return False
        cmd = format_joint_command_rad(joints_rad)
        return self.send_line(cmd)

    def read_line(self) -> Optional[str]:
        with self._lock:
            if not self.is_open:
                return None
            try:
                assert self._ser is not None
                raw = self._ser.readline()
                return raw.decode("ascii", errors="ignore").strip()
            except Exception:
                return None

    def wait_for_line(self, timeout_sec: float = 30.0) -> Optional[str]:
        """Lit une ligne complète (jusqu’à \\n) avec timeout total (ex. attente ``DONE``)."""
        deadline = time.monotonic() + max(0.01, float(timeout_sec))
        while time.monotonic() < deadline:
            with self._lock:
                if not self.is_open:
                    self._last_error = "Serial port not open"
                    return None
                try:
                    assert self._ser is not None
                    remain = deadline - time.monotonic()
                    if remain <= 0:
                        return None
                    self._ser.timeout = min(0.25, remain)
                    raw = self._ser.readline()
                except Exception:
                    return None
            if raw:
                return raw.decode("ascii", errors="ignore").strip()
        return None

    def wait_for_done(self, timeout_sec: float = 120.0, token: str = "DONE") -> bool:
        """Ignore les lignes vides / bruit jusqu’à une ligne qui contient ``token`` (ex. DONE Arduino)."""
        deadline = time.monotonic() + max(0.01, float(timeout_sec))
        tok = token.strip().upper()
        while time.monotonic() < deadline:
            line = self.wait_for_line(timeout_sec=max(0.05, deadline - time.monotonic()))
            if line is None:
                continue
            if line.upper() == tok or tok in line.upper():
                return True
        return False


def run_serial_reader(
    bridge: SerialArduinoBridge,
    on_line: Callable[[str], None],
    stop_event: threading.Event,
    poll_s: float = 0.05,
) -> None:
    while not stop_event.is_set():
        line = bridge.read_line()
        if line:
            on_line(line)
        else:
            time.sleep(poll_s)
