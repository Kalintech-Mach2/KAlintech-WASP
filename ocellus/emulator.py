"""A pretend OCELLUS 2 for testing everything before the hardware exists.

It speaks exactly the same serial protocol as firmware/ocellus/ocellus.ino, and behaves like it (SCAN/LIVE/RAW,
pan moves, settling, spin speed). It measures a COMB scene. Its 'true' calibration is deliberately
NOT the design values (lens and baseline are never exact, the encoder magnet sits at a random angle)
so the calibration tools have something real to find.

Emulator-only commands:  BOARD <m>  a 30 cm white board <m> straight ahead at laser height (0 = remove)
                         AIM <deg>  turn the stopped head by hand to this elevation
"""
import math
import struct

import numpy as np

from comb.scenes import load_scene
from . import protocol as P

NPIX = 128


class FakeOcellus:
    def __init__(self, scene="studio", seed=1, rate=1500.0, K=20.16 * 1.035, p_inf=5.3, a0_deg=37.0,
                 spin_dir=-1, pixel_sigma=0.125):
        self.scene = load_scene(scene) if isinstance(scene, str) else scene
        self.rng = np.random.default_rng(seed)
        self.rate = rate
        self.true = {"K": K, "p_inf": p_inf, "a0_deg": a0_deg, "spin_dir": spin_dir, "height_m": float(self.scene.device[2])}
        self.pixel_sigma = pixel_sigma
        self.t = 0.0
        self.mode = 0
        self.spin_target = 0.0
        self.spin = 0.0
        self.alpha = 0.0                 # true beam elevation (rad), forwards-level = 0
        self.pan = 0.0
        self.pan_target = 0.0
        self.exposure_us = 200
        self.board = None
        self.out = bytearray()
        self.inbuf = b""
        self.next_status = 0.0
        self.next_frame = 0.0
        self.pending = []                # samples not yet sent
        self.scan = None
        self.stats = [0, 0]
        self.sample_debt = 0.0
        self.bin_max = 4                 # range boost, as in the firmware (BIN 1 = off)
        self.bin = []                    # faint samples waiting: (angle16, p_true or nan, peak)

    # ------------------------------------------------------------ link side
    def write(self, data):
        self.inbuf += data
        while b"\n" in self.inbuf:
            line, self.inbuf = self.inbuf.split(b"\n", 1)
            self._command(line.decode(errors="replace").strip())

    def read(self):
        out, self.out = bytes(self.out), bytearray()
        return out

    def _send(self, ptype, payload):
        self.out += P.encode(ptype, payload)

    def _text(self, s):
        self._send(P.P_TEXT, s.encode())

    def _command(self, line):
        if not line:
            return
        parts = line.split()
        cmd, args = parts[0].upper(), [float(a) for a in parts[1:]]
        arg = lambda i, d: args[i] if len(args) > i else d
        if cmd == "PING":
            self._text("OCELLUS 2 v1 ready (emulator)")
        elif cmd == "RAW":
            self.mode = 1
        elif cmd == "LIVE":
            self.mode = 2
        elif cmd == "STOP":
            self._flush(P.LIVE_SLICE)
            self.mode, self.spin_target = 0, 0.0
        elif cmd == "SPIN":
            self.spin_target = min(10.0, max(0.0, arg(0, 5.0)))
        elif cmd == "BIN":
            self.bin_max, self.bin = int(min(4, max(1, arg(0, 4)))), []
        elif cmd == "EXP":
            self.exposure_us = int(min(5000, max(0, arg(0, 200))))
        elif cmd == "PAN":
            self.pan_target = min(95.0, max(-95.0, arg(0, 0.0)))
        elif cmd == "HOME":
            self.pan, self.pan_target = -95.0, 0.0
        elif cmd == "SCAN":
            self.scan = {"slices": int(arg(0, 240)), "step": arg(1, 0.75), "start": arg(2, -90.0),
                         "revs": int(arg(3, 2)), "slice": 0, "phase": 0, "t": 0.0, "a_start": 0.0}
            if self.spin_target < 1:
                self.spin_target = 5.0
            self.mode = 3
        elif cmd == "BOARD":
            self.board = arg(0, 0.0) or None
        elif cmd == "AIM":
            self.alpha = math.radians(arg(0, 0.0))
            self.spin = 0.0                              # held by hand
        else:
            self._text("? commands: PING RAW LIVE STOP SPIN EXP PAN HOME SCAN")

    # ------------------------------------------------------------ physics
    def _measure(self, alphas):
        """True ranges + signal for beams at elevations `alphas` and the current pan."""
        n = len(alphas)
        psi = math.radians(self.pan)
        h = np.array([math.sin(psi), math.cos(psi), 0.0])
        dirs = np.cos(alphas)[:, None] * h + np.sin(alphas)[:, None] * np.array([0, 0, 1.0])
        r, obj, nrm = self.scene.raycast(self.scene.device, dirs)
        refl = np.zeros(n)
        hit = obj >= 0
        kinds = np.array([self.scene.mat[o]["kind"] if o >= 0 else "none" for o in obj])
        refl[hit] = [self.scene.mat[o]["refl"] for o in obj[hit]]
        cosi = np.abs((nrm * dirs).sum(1))
        refl = refl * np.clip(0.3 + 0.7 * cosi, 0, 1)
        refl[(kinds == "glass") | (kinds == "mirror") | (kinds == "black")] = 0.0   # no usable dot
        r = np.where(hit, r, np.inf)
        if self.board:                                   # a 30 cm white board straight ahead at laser height
            a = (alphas + math.pi) % (2 * math.pi) - math.pi
            on = (np.abs(a) < math.atan2(0.15, self.board)) & (abs(self.pan) < 8) & (self.board < r)
            r = np.where(on, self.board, r)
            refl = np.where(on, 0.85, refl)
        scale = (0.5 + self.exposure_us / 400.0)          # longer exposure, more signal
        peak = np.where(np.isfinite(r), 3000.0 * refl / np.maximum(r, 0.05) ** 2 * scale, 0.0)
        return r, peak

    def _dot(self, r, peak):
        """What the firmware would report: centroid (q6), peak, saturated."""
        T = self.true
        n = len(r)
        sigma = np.clip(self.pixel_sigma * np.sqrt(300.0 / np.maximum(peak, 1.0)), 0.06, 0.6)
        with np.errstate(divide="ignore", invalid="ignore"):
            p = T["p_inf"] + T["K"] / r + self.rng.normal(0, 1, n) * sigma
        ok = (peak >= 60) & np.isfinite(p) & (p > 1.5) & (p < NPIX - 2) & (self.rng.random(n) > 0.01)
        q6 = np.where(ok, np.clip(np.round(p * 64), 1, 65535), 0).astype(int)
        sat = peak > 4000
        return q6, np.minimum(peak, 32767).astype(int), sat

    def _angle16(self, alpha):
        T = self.true
        a = T["a0_deg"] + math.degrees(alpha) / T["spin_dir"]
        return int(round((a % 360.0) * 65536 / 360.0)) & 0xFFFF

    # ------------------------------------------------------------ time
    def step(self, dt):
        """Advance the device by dt seconds of its own time."""
        end = self.t + dt
        while self.t < end - 1e-9:
            h = min(0.01, end - self.t)
            self._tick(h)
            self.t += h

    def _tick(self, h):
        self.spin += (self.spin_target - self.spin) * min(1.0, h / 0.25)     # motor time constant
        if abs(self.spin - self.spin_target) < 0.01:
            self.spin = self.spin_target
        dp = self.pan_target - self.pan
        self.pan += max(-120 * h, min(120 * h, dp))
        if self.t >= self.next_status:
            self.next_status = self.t + 0.2
            sps = self.stats[0] / 0.2
            self._send(P.P_STATUS, struct.pack("<HhBHHBB", int(round(self.spin * 100)), int(round(self.pan * 100)),
                       self.mode, self.exposure_us, int(sps), int(100 * self.stats[1] / self.stats[0]) if self.stats[0] else 0, 1 | 2 | (4 if abs(dp) > 1e-6 else 0)))
            self.stats = [0, 0]
        if self.mode == 1:
            self.alpha += 2 * math.pi * self.spin * h
            if self.t >= self.next_frame:
                self.next_frame = self.t + 0.05
                self._raw_frame()
            return
        if self.mode == 2:
            self._sample_for(h, P.LIVE_SLICE)
            return
        if self.mode == 3:
            sc = self.scan
            if sc["phase"] == 0:
                self.pan_target = sc["start"] + sc["slice"] * sc["step"]
                sc["phase"], sc["t"] = 1, self.t
                self.alpha += 2 * math.pi * self.spin * h
            elif sc["phase"] == 1:
                self.alpha += 2 * math.pi * self.spin * h
                if abs(self.pan - self.pan_target) > 1e-6:
                    sc["t"] = self.t
                elif self.t - sc["t"] >= 0.55 and self.spin >= 0.8 * self.spin_target:
                    sc["phase"], sc["a_start"] = 2, self.alpha
            else:
                self._sample_for(h, sc["slice"])
                if self.alpha - sc["a_start"] >= 2 * math.pi * sc["revs"]:
                    self._flush(sc["slice"])
                    self._send(P.P_SLICE_DONE, struct.pack("<HH", sc["slice"], sc["slices"]))
                    sc["slice"] += 1
                    if sc["slice"] >= sc["slices"]:
                        self.mode, self.spin_target = 0, 0.0
                        self._text("scan done")
                    else:
                        sc["phase"] = 0
            return
        self.alpha += 2 * math.pi * self.spin * h

    def _sample_for(self, h, slice_id):
        self.sample_debt += h * self.rate
        n = int(self.sample_debt)
        self.sample_debt -= n
        if n <= 0:
            return
        w = 2 * math.pi * self.spin / self.rate
        alphas = self.alpha + w * np.arange(1, n + 1)
        self.alpha = float(alphas[-1]) if self.spin > 0 else self.alpha
        r, peak = self._measure(alphas)
        T = self.true
        with np.errstate(divide="ignore", invalid="ignore"):
            p_true = T["p_inf"] + T["K"] / r
        on_sensor = np.isfinite(p_true) & (p_true > 1.5) & (p_true < NPIX - 2)
        alive = self.rng.random(n) > 0.01
        for i in range(n):
            ang = self._angle16(alphas[i])
            pk = float(peak[i]) if on_sensor[i] and alive[i] else 0.0
            if pk >= 60:                                     # a normal dot
                if self.bin:
                    self._emit_bin(slice_id)
                self._emit(ang, p_true[i], pk, slice_id)
            elif self.bin_max > 1:                           # too faint: add it to the range-boost bin
                self.bin.append((ang, p_true[i] if pk > 0 else np.nan, pk))
                tot, k = sum(b[2] for b in self.bin), len(self.bin)
                if tot >= 60 * math.sqrt(k) or k >= self.bin_max:
                    self._emit_bin(slice_id)
            else:
                self._emit(ang, np.nan, 0.0, slice_id)

    def _emit(self, ang, p, pk, slice_id, eff_peak=None):
        sigma = min(0.6, max(0.06, self.pixel_sigma * math.sqrt(300.0 / max(eff_peak or pk, 1.0))))
        ok = pk > 0 and np.isfinite(p)
        q6 = int(np.clip(round((p + self.rng.normal(0, sigma)) * 64), 1, 65535)) if ok else 0
        self.stats[0] += 1
        self.stats[1] += q6 > 0
        self.pending.append((ang, q6, int(min(pk, 32767)), pk > 4000))
        if len(self.pending) == 48:
            self._flush(slice_id)

    def _emit_bin(self, slice_id):
        k = len(self.bin)
        tot = sum(b[2] for b in self.bin)
        a0 = self.bin[0][0]
        rel = [((a - a0 + 0x8000) & 0xFFFF) - 0x8000 for a, _, _ in self.bin]
        ang = (a0 + int(sum(rel) / k)) & 0xFFFF
        ps = [(p, w) for _, p, w in self.bin if w > 0 and np.isfinite(p)]
        if tot >= 60 * math.sqrt(k) and ps:
            p = sum(p * w for p, w in ps) / sum(w for _, w in ps)
            self._emit(ang, p, tot, slice_id, eff_peak=tot / math.sqrt(k))
        else:
            self._emit(ang, np.nan, 0.0, slice_id)
        self.bin = []

    def _flush(self, slice_id):
        if self.pending:
            self._send(P.P_SAMPLES, P.samples_payload(slice_id, self.pan, self.pending))
            self.pending = []

    def _raw_frame(self):
        x = np.arange(NPIX)
        amb = 250 + 150 * np.sin(x / 17.0 + self.t) + 80 * np.exp(-((x - 90) / 6.0) ** 2)   # room light + a lamp
        off = amb + self.rng.normal(0, 6, NPIX)
        on = amb + self.rng.normal(0, 6, NPIX)
        r, peak = self._measure(np.array([self.alpha]))
        q6, pk, sat = self._dot(r, peak)
        if q6[0]:
            p = q6[0] / 64.0
            on = on + min(pk[0], 3800) * np.exp(-0.5 * ((x - p) / 1.1) ** 2)
        on, off = np.clip(on, 0, 4095).astype(int), np.clip(off, 0, 4095).astype(int)
        self._send(P.P_FRAME, struct.pack("<" + "H" * (2 * NPIX + 1), *on, *off, self._angle16(self.alpha)))
