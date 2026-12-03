"""Byte transport for the HTFP link: a pyserial port or the simulated board.

Framing and decoding live in htfp_protocol / link; this only moves bytes and
(re)opens the port. The SiK radio check (rfd_modem) runs right after a real
port opens.
"""
from __future__ import annotations

import time
from typing import Optional

SIM_PORTS = {"dummy", "test", "testing", "sim", "simulation"}


def is_sim_port(port: str) -> bool:
    return str(port).strip().lower() in SIM_PORTS


class Radio:
    def __init__(self, port: str, baudrate: int = 115200, *, sim_rate_hz: Optional[float] = None,
                 sim_loss: float = 0.0) -> None:
        self.port = str(port)
        self.baudrate = int(baudrate)
        self.simulate = is_sim_port(self.port)
        self.ser = None
        self.sim = None
        self.last_error = ""
        self._sim_rate_hz = sim_rate_hz
        self._sim_loss = sim_loss

    # -- connection --
    def open(self) -> bool:
        if self.is_connected():
            return True
        if self.simulate:
            from htfp_sim import SimBoard
            self.sim = SimBoard(conv_rate_hz=self._sim_rate_hz, loss=self._sim_loss)
            return True
        try:
            import serial
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.02, write_timeout=0.5)
            try:
                self.ser.reset_input_buffer()
            except Exception:
                pass
            self.last_error = ""
            return True
        except Exception as e:
            self.ser = None
            self.last_error = str(e)
            return False

    def is_connected(self) -> bool:
        if self.simulate:
            return self.sim is not None
        return self.ser is not None and bool(getattr(self.ser, "is_open", False))

    def close(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.sim = None

    def set_baudrate(self, baud: int) -> None:
        self.baudrate = int(baud)
        if self.ser is not None:
            self.ser.baudrate = self.baudrate

    # -- IO --
    def read(self) -> bytes:
        """Whatever is available (blocks up to ~20 ms on a real port)."""
        if self.simulate:
            if self.sim is None:
                return b""
            time.sleep(0.005)
            return self.sim.read()
        if self.ser is None:
            return b""
        try:
            n = self.ser.in_waiting
            return self.ser.read(n if n else 1)
        except Exception as e:
            self.last_error = str(e)
            self.close()
            raise ConnectionError(self.last_error) from e

    def write(self, data: bytes) -> None:
        if self.simulate:
            if self.sim is not None:
                self.sim.write(data)
            return
        if self.ser is None:
            raise ConnectionError("port not open")
        try:
            self.ser.write(data)
        except Exception as e:
            self.last_error = str(e)
            self.close()
            raise ConnectionError(self.last_error) from e
