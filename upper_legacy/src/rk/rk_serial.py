"""One port owner and sequence counter for all chassis requests."""
from pathlib import Path
import sys
from .rk_protocol import FrameParser, build_frame, build_velocity_frame

_vendor = Path(__file__).resolve().parent.parent / 'vendor'
if _vendor.is_dir() and str(_vendor) not in sys.path:
    sys.path.insert(0, str(_vendor))
try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = list_ports = None


class RkSerial:
    def __init__(self, port=None, *, sequence=0):
        self.port = port
        self._sequence = sequence & 0xFFFF
        self.tx_count = 0
        self.parser = FrameParser()

    @property
    def connected(self):
        return self.port is not None and self.port.is_open

    def open(self, port, baud):
        if serial is None:
            raise OSError('pyserial is unavailable')
        if self.port is not None:
            raise OSError('The chassis port is already open')
        self.port = serial.Serial(port, baud, timeout=0, write_timeout=0.5)
        self.parser = FrameParser()
        self.tx_count = 0
        # Keep sequence monotonic across a fast reconnect to the same MCU.

    def close(self, *, stop=True):
        port = self.port
        if port is None:
            return
        try:
            if stop and self.connected:
                self.send(build_velocity_frame, 0, 0, 0, False, True)
                port.flush()
        finally:
            self.port = None
            self.parser = FrameParser()
            port.close()

    def send(self, builder, *args, avoid_sequence=None, **kwargs):
        if not self.connected:
            raise OSError('The chassis port is closed')
        sequence = self._sequence
        if sequence == avoid_sequence:
            sequence = (sequence + 1) & 0xFFFF
        frame = builder(sequence, *args, **kwargs)
        # A short write can still contain part of the frame. Never reuse its ID.
        self._sequence = (sequence + 1) & 0xFFFF
        if self.port.write(frame) != len(frame):
            raise OSError('Chassis frame was only partially written')
        self.tx_count += 1
        return sequence

    def send_frame(self, kind, payload=b''):
        return self.send(lambda sequence: build_frame(kind, sequence, payload))

    def read_available(self):
        if not self.connected:
            return b''
        waiting = self.port.in_waiting
        return self.port.read(waiting) if waiting else b''
