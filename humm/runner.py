"""Glue: link -> decoder -> amplitudes -> Detector. Used by the server, the tests and headless runs."""
from collections import deque

import numpy as np

from .dsp import Detector, amplitudes


class Humm:
    def __init__(self, link, auto_calibrate_s=None):
        self.link = link
        self.det = Detector()
        self.frames = deque(maxlen=300)                  # recent amplitude frames for the waterfall
        self.n_csi, self.t, self._ts0, self._wrap, self._last_ts = 0, 0.0, None, 0, None
        if auto_calibrate_s:
            self.det.calibrate(auto_calibrate_s)

    def _time(self, ts_us):
        if self._last_ts is not None and ts_us < self._last_ts - 2**31:
            self._wrap += 2**32
        self._last_ts = ts_us
        t = (ts_us + self._wrap) / 1e6
        if self._ts0 is None:
            self._ts0 = t
        return t - self._ts0

    def step(self):
        for p in self.link.packets():
            if p["type"] != "csi":
                continue
            a = amplitudes(p["iq"])
            if a is None:
                continue
            self.t = self._time(p["ts_us"])
            self.n_csi += 1
            self.frames.append(a)
            self.det.push(self.t, a)

    def state(self):
        d = self.det
        on, off = d.thresholds
        st = self.link.last_status or {}
        return {"state": d.state, "motion": d.motion, "on": on, "off": off,
                "breath_bpm": d.breath_bpm, "breath_snr": d.breath_snr, "t": self.t,
                "rate": st.get("csi_rate"), "rssi": st.get("rssi"), "channel": st.get("channel"),
                "connected": st.get("connected"), "frames": self.n_csi,
                "calibrating_left": d._cal["left"] if d._cal else None,
                "history": [[round(t, 2), round(m, 5)] for t, m in list(d.history)[-600:]],
                "texts": self.link.texts[-5:]}

    def waterfall(self):
        if not self.frames:
            return np.zeros((0, 52), np.uint8)
        a = np.asarray(self.frames)
        rel = a / np.maximum(a.mean(axis=0), 1e-6) - 1.0            # each subcarrier vs its own average
        return np.clip(128 + rel / 0.25 * 127, 0, 255).astype(np.uint8)
