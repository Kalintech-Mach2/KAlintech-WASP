"""Talking to HUMM: the real ESP32 over USB serial, or the emulator. Same interface either way."""
import glob
import time

from .protocol import Decoder


def find_ports():
    """Likely ESP32 dev-board ports (CP210x / CH340 USB chips)."""
    pats = ["/dev/cu.usbserial*", "/dev/cu.SLAB_USBtoUART*", "/dev/cu.wchusbserial*", "/dev/ttyUSB*", "/dev/ttyACM*"]
    return sorted(p for g in pats for p in glob.glob(g))


class Link:
    def __init__(self):
        self.dec = Decoder()
        self.last_status = None
        self.texts = []

    def send(self, line):
        self._write((line.strip() + "\n").encode())

    def packets(self):
        out = self.dec.feed(self._read())
        for p in out:
            if p["type"] == "status":
                self.last_status = p
            elif p["type"] == "text":
                self.texts = (self.texts + [p["text"]])[-20:]
        return out

    def _idle(self):
        time.sleep(0.005)

    def sim_time(self):
        return time.monotonic()

    def close(self):
        pass


class SerialLink(Link):
    def __init__(self, port):
        super().__init__()
        import serial                                    # pip install pyserial
        self.ser = serial.Serial(port, 921600, timeout=0)
        self.port = port

    def _write(self, b):
        self.ser.write(b)

    def _read(self):
        n = self.ser.in_waiting
        return self.ser.read(n) if n else b""

    def close(self):
        self.ser.close()
