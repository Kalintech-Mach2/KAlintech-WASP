"""Talking to a OCELLUS 2: a real one over USB serial, or the emulator. Same interface either way."""
import glob
import time

from .protocol import Decoder


def find_ports():
    """Likely Pico serial ports (macOS: /dev/cu.usbmodem*, Linux: /dev/ttyACM*)."""
    return sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*") + glob.glob("/dev/tty.usbmodem*"))


class Link:
    def __init__(self):
        self.dec = Decoder()
        self.last_status = None

    def send(self, line):
        self._write((line.strip() + "\n").encode())

    def packets(self):
        out = self.dec.feed(self._read())
        for p in out:
            if p["type"] == "status":
                self.last_status = p
        return out

    def wait_for(self, pred, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for p in self.packets():
                if pred(p):
                    return p
            self._idle()
        return None

    def _idle(self):
        time.sleep(0.005)

    def sim_time(self):
        """The device's own clock (real time for hardware, emulated time for the emulator)."""
        return time.monotonic()

    def close(self):
        pass


class SerialLink(Link):
    def __init__(self, port):
        super().__init__()
        import serial                                   # pip install pyserial
        self.ser = serial.Serial(port, 921600, timeout=0)
        self.port = port

    def _write(self, b):
        self.ser.write(b)

    def _read(self):
        n = self.ser.in_waiting
        return self.ser.read(n) if n else b""

    def close(self):
        try:
            self.send("STOP")
        finally:
            self.ser.close()


class EmuLink(Link):
    """The emulator. speed=1: real time. speed=k: k times faster (a 4-minute scan in seconds).
    fixed_dt: advance exactly this much emulated time per read, ignoring the wall clock, so a run
    gives the same answer every time (tests use this)."""

    def __init__(self, scene="studio", seed=1, speed=1.0, fixed_dt=None, **true_calib):
        super().__init__()
        from .emulator import FakeOcellus
        self.dev = FakeOcellus(scene, seed=seed, **true_calib)
        self.speed = speed
        self.fixed_dt = fixed_dt
        self.t_wall = time.monotonic()
        self.port = f"emulator ({self.dev.scene.name})"

    def _write(self, b):
        self.dev.write(b)

    def _read(self):
        now = time.monotonic()
        dt = self.fixed_dt if self.fixed_dt else min(0.25, now - self.t_wall) * self.speed
        self.t_wall = now
        if dt > 0:
            self.dev.step(dt)
        return self.dev.read()

    def _idle(self):
        if not self.fixed_dt:
            time.sleep(0.002 if self.speed > 1 else 0.01)

    def sim_time(self):
        return self.dev.t


def open_link(port=None, emulate=None, speed=1.0, seed=1):
    if emulate:
        return EmuLink(emulate if isinstance(emulate, str) else "studio", seed=seed, speed=speed)
    port = port or (find_ports() or [None])[0]
    if not port:
        raise SystemExit("no OCELLUS 2 found: plug the Pico in, or use --emulate. (ports seen: none)")
    return SerialLink(port)
