"""Makes a real (or emulated) OCELLUS 2 look like COMB's simulated Scanner, so comb/server.py can show it live."""
import time

import numpy as np

from .calib import Calib
from .session import ScanSession


class RealRoom:
    """Stand-in for a COMB scene: there's no 'true' room when the sensor is real."""

    def __init__(self, height, name):
        self.name = name
        self.device = np.array([0.0, 0.0, height])
        self.truth = {}
        self.n_tris = 0

    def mesh_json(self):
        return []


class K2Scanner:
    def __init__(self, link, calib_path=None, slices=240, step=0.75, start=-90.0, revs=2):
        self.link = link
        self.calib = Calib.load(calib_path) if calib_path else Calib.load()
        self.scene = RealRoom(self.calib.height_m, f"Real room: OCELLUS 2 on {link.port}")
        self.session = ScanSession(link, self.calib, slices, step, start, revs)
        self.slices = slices
        self.total_time = slices * (revs / 5.0 + 0.55 + step / 120.0)
        self.cast = None
        self.status = "ready"
        self.t_start = None
        self.t_paused = 0.0

    # COMB's Scanner interface ----------------------------------------
    @property
    def points(self):
        return self.session.points

    @property
    def n(self):
        return self.session.n

    @property
    def progress(self):
        return self.session.progress

    def start(self):
        if self.status in ("ready", "done"):
            self.session = ScanSession(self.link, self.calib, self.slices, self.session.step,
                                       self.session.start_deg, self.session.revs)
            self.session.start()
            self.t_start = time.monotonic()
        else:
            self.session.resume()
        self.status = "scanning"

    def pause(self):
        self.session.stop()
        self.status = "paused"

    def advance(self, dt):
        st = self.session.poll()
        if st == "done" and self.status == "scanning":
            self.status = "done"
        return self.status

    def stats(self):
        s = self.session
        el = (time.monotonic() - self.t_start) if self.t_start else 0.0
        st = self.link.last_status or {}
        return {
            "status": self.status, "progress": s.progress, "slice": s.done_slices, "slices": s.slices,
            "pan_deg": st.get("pan_deg", s.pan_deg), "elapsed_s": el, "total_s": self.total_time,
            "eta_s": max(0.0, self.total_time * (1 - s.progress)) if s.progress else self.total_time,
            "points": int(s.n), "dropout_pct": 100.0 * (1 - s.valid / s.samples) if s.samples else 0.0,
            "range_noise_mm": None,
            "sensor": {"key": "ocellus_real", "name": f"KAlintech OCELLUS 2 (real): {self.link.port}",
                       "price": "calibrated" if self.calib.fitted else "NOT calibrated: run ocellus/tool.py calibrate",
                       "mode": "rotating_2d"},
            "scene": {"key": "real", "name": self.scene.name, "triangles": 0},
            "people": False, "effects": True, "artefacts": {},
            "ocellus": {"spin_rev_s": st.get("rev_s"), "samples_per_s": st.get("samples_per_s"),
                       "valid_pct": st.get("valid_pct"), "magnet_ok": st.get("magnet_ok")},
        }
