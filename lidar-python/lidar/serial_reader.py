"""
Raw byte source for the M1C1_Mini LIDAR.

The reader owns nothing but the serial port — no parsing, no buffering
beyond what pyserial does internally. Higher layers consume bytes and
decide how to frame them.
"""
from __future__ import annotations

import serial


class SerialReader:
    def __init__(self, port: str, baudrate: int = 153600, timeout: float = 0.1):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._ser: serial.Serial | None = None

    def open(self) -> None:
        self._ser = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=self.timeout,
        )

    def close(self) -> None:
        if self._ser is not None and self._ser.is_open:
            self._ser.close()

    def read(self, n: int = 1) -> bytes:
        """Read up to n bytes. May return fewer on timeout. Never blocks forever."""
        assert self._ser is not None, "Call open() first"
        return self._ser.read(n)

    def in_waiting(self) -> int:
        assert self._ser is not None, "Call open() first"
        return self._ser.in_waiting

    def __enter__(self) -> "SerialReader":
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()
