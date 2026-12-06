"""Things you do with a OCELLUS 2: calibrate it, level it, scan a room. Work the same on hardware and emulator."""
import math
import time

import numpy as np

from .calib import Calib, fit_range, fit_level
from .geometry import to_points, slice_profile


def _is_emu(link):
    return hasattr(link, "dev")


def collect_live(link, seconds, valid_only=True):
    """Stream LIVE samples for `seconds` (device time on the emulator, wall time on hardware)."""
    a, c, pk = [], [], []
    link.send("LIVE")
    end = time.monotonic() + seconds / getattr(link, "speed", 1.0)
    while time.monotonic() < end:
        for p in link.packets():
            if p["type"] == "samples":
                a += p["angle16"]; c += p["centroid_q6"]; pk += p["peak"]
        link._idle()
    link.send("STOP")
    a, c, pk = np.array(a), np.array(c), np.array(pk)
    if valid_only:
        ok = c > 0
        a, c, pk = a[ok], c[ok], pk[ok]
    return a, c, pk


# ---------------------------------------------------------------- range calibration
def measure_board(link, distance_m, seconds=1.5):
    """Median dot position with the white board at `distance_m` (head stopped, aimed at the board)."""
    link.send("SPIN 0")
    if _is_emu(link):
        link.send(f"BOARD {distance_m}")
        link.send("AIM 0")
    t_end = time.monotonic() + 1.0 / getattr(link, "speed", 1.0)          # let the head stop moving
    while time.monotonic() < t_end:
        link.packets(); link._idle()
    a, c, pk = collect_live(link, seconds)
    if len(c) < 20:
        return None, len(c), 0.0
    px = c / 64.0
    return float(np.median(px)), len(c), float(np.std(px))


def calibrate_range(link, distances, ask=None, calib=None):
    """ask(distance) is called before each measurement (to tell a human where to put the board)."""
    calib = calib or Calib.load()
    rows = []
    for d in distances:
        if ask and ask(d) is False:
            continue
        p, n, sd = measure_board(link, d)
        rows.append((d, p, n, sd))
    if _is_emu(link):
        link.send("BOARD 0")
    good = [(d, p) for d, p, n, sd in rows if p is not None]
    K, p_inf, err = fit_range([g[0] for g in good], [g[1] for g in good])
    calib.K, calib.p_inf, calib.fitted = float(K), float(p_inf), True
    calib.rms_mm = float(np.sqrt(np.mean(err ** 2)) * 1000)
    return calib, rows, err


# ---------------------------------------------------------------- levelling (encoder zero + spin direction + height)
def level(link, height_m, calib=None, seconds=3.0, board_m=1.0):
    """Head spinning, pan 0, white board `board_m` straight ahead at laser height.
    Finds which encoder angle is 'level forwards', which way it spins, and the true laser height:
      - the floor must be a flat line `height_m` below the laser (tape-measure it)
      - the board must be in FRONT (that's what separates forwards from backwards)"""
    calib = calib or Calib.load()
    link.send("PAN 0")
    link.send("SPIN 5")
    if _is_emu(link):
        link.send(f"BOARD {board_m}")
    t_end = time.monotonic() + 4.0 / getattr(link, "speed", 1.0)       # spin up + pan
    while time.monotonic() < t_end:
        link.packets(); link._idle()
    a, c, pk = collect_live(link, seconds)
    link.send("SPIN 0")
    if _is_emu(link):
        link.send("BOARD 0")
    if len(c) < 200:
        raise RuntimeError(f"only {len(c)} returns: is the laser on and the head spinning?")
    r = calib.range_m(c)
    ang = np.radians(a * 360.0 / 65536.0)
    ok = np.isfinite(r)
    r, ang = r[ok], ang[ok]
    best = None
    for sd in (1, -1):
        for a0 in np.radians(np.arange(0, 360, 1.0)):
            al = sd * (ang - a0)
            d, z = r * np.cos(al), r * np.sin(al)
            floor = ((np.abs(z + height_m) < 0.06) & (np.abs(d) > 0.5)).sum()
            board = ((np.abs(d - board_m) < 0.12) & (np.abs(z) < 0.2)).sum()
            score = floor + 20 * board
            if best is None or score > best[0]:
                best = (score, sd, math.degrees(a0))
    _, sd, a0 = best
    calib.spin_dir, calib.a0_deg = int(sd), float(a0)
    d, z = slice_profile(calib, a, c)
    tilt, h = fit_level(d, z)
    calib.a0_deg = float((calib.a0_deg + calib.spin_dir * tilt) % 360.0)
    calib.height_m = float(h)
    return calib, {"tilt_fixed_deg": tilt, "height_m": h, "points": int(len(c))}


# ---------------------------------------------------------------- scanning
class ScanSession:
    """Runs SCAN on the device and turns what comes back into 3D points as it arrives."""

    def __init__(self, link, calib=None, slices=240, step=0.75, start=-90.0, revs=2, boost=True, cleanup=True):
        """boost: firmware range boost (adds up faint frames). cleanup: scan-line clean-up on the laptop."""
        self.link, self.calib = link, calib or Calib.load()
        self.boost, self.cleanup = boost, cleanup
        self.slice_start = 0
        from comb.scanner import load_sensor
        self.sp = load_sensor("ocellus_2")         # design noise model: decides what counts as the same surface
        self.slices, self.step, self.start_deg, self.revs = slices, step, start, revs
        self.points = np.zeros((slices * 1200, 4), np.float32)
        self.n = 0
        self.done_slices = 0
        self.samples = 0
        self.valid = 0
        self.status = "ready"
        self.pan_deg = start
        self.t0 = None
        self.messages = []
        self.slice_offset = 0          # after a pause the device restarts at slice 0 of the remaining part

    def start(self):
        self.link.send("STOP")
        self.link.send(f"BIN {4 if self.boost else 1}")
        self.link.send(f"SCAN {self.slices} {self.step} {self.start_deg} {self.revs}")
        self.status, self.t0 = "scanning", time.monotonic()

    def stop(self):
        self.link.send("STOP")
        self.status = "paused"

    def resume(self):
        """The firmware can't continue mid-scan, so ask for just the slices that are left."""
        done = self.done_slices
        self.slice_offset = done
        self.link.send(f"SCAN {self.slices - done} {self.step} {self.start_deg + done * self.step} {self.revs}")
        self.status = "scanning"

    def poll(self):
        for p in self.link.packets():
            t = p["type"]
            if t == "samples" and p["slice"] is not None:
                self.samples += len(p["centroid_q6"])
                pts, inten = to_points(self.calib, p["angle16"], p["centroid_q6"], p["pan_deg"], p["peak"])
                self.valid += len(pts)
                self.pan_deg = p["pan_deg"]
                m = min(len(pts), len(self.points) - self.n)
                self.points[self.n:self.n + m, :3] = pts[:m]
                self.points[self.n:self.n + m, 3] = inten[:m]
                self.n += m
            elif t == "slice_done":
                self.done_slices = self.slice_offset + p["slice"] + 1
                if self.cleanup and self.n - self.slice_start > 10:
                    from comb.clean import smooth_scanline
                    seg = self.points[self.slice_start:self.n, :3]
                    self.points[self.slice_start:self.n, :3] = smooth_scanline(seg, (0.0, 0.0, self.calib.height_m), self.sp)
                self.slice_start = self.n
            elif t == "text":
                self.messages.append(p["text"])
                if "scan done" in p["text"]:
                    self.status = "done"
            elif t == "status":
                self.pan_deg = p["pan_deg"] if self.status != "scanning" else self.pan_deg
        return self.status

    @property
    def progress(self):
        return self.done_slices / self.slices if self.slices else 0.0

    def run(self, on_progress=None, timeout=None):
        self.start()
        t_end = None if timeout is None else time.monotonic() + timeout
        last = -1
        while self.poll() != "done":
            if on_progress and self.done_slices != last:
                last = self.done_slices
                on_progress(self)
            if t_end and time.monotonic() > t_end:
                raise TimeoutError("scan didn't finish")
            self.link._idle()
        return self.points[:self.n]
