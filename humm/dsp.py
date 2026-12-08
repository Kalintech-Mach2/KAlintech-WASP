"""Turning raw CSI into "empty / moving / still".

ESP32 L-LTF CSI = 64 subcarriers, each an (imag, real) int8 pair. Subcarrier 0 is DC and 27..37 are guard
bands (always ~0), which leaves 52 useful ones.

Motion: someone moving changes the multipath, so every subcarrier's amplitude starts to wobble fast. We
normalise each frame (removes the radio's automatic gain changes), then take the median over subcarriers
of the spread of frame-to-frame changes over the last second. Breathing is far too slow to show up there,
so a person sitting still does not count as "moving". Calibrating on an empty house gives the noise floor.

Breathing: a still chest moves ~5 mm; at 2.4 GHz (12.5 cm wavelength) that is enough to ripple the
amplitude slowly. We take the strongest common component of the last 20 s (PCA), look at its spectrum
between 0.15 and 0.6 Hz (9-36 breaths/min) and accept a peak that stands well above the rest of the band.
"""
from collections import deque

import numpy as np

VALID = np.r_[1:27, 38:64]          # the 52 useful L-LTF subcarriers


def amplitudes(iq):
    iq = np.asarray(iq, dtype=np.float32)
    if iq.size < 128:
        return None
    im, re = iq[0:128:2], iq[1:128:2]
    a = np.hypot(re, im)[VALID]
    m = a.mean()
    return a / m if m > 1e-6 else None


class Detector:
    """Feed amplitude frames with their time; read .state, .motion, .breath_bpm."""

    def __init__(self, fs=100.0, win_s=1.0, breath_s=20.0,
                 still_hold_s=30.0, empty_hold_s=8.0, breath_snr_min=25.0):
        self.fs = fs
        self.win = deque(maxlen=int(win_s * fs))
        self.slow = deque(maxlen=int(breath_s * 10))            # 10 Hz decimated history for breathing
        self._acc, self._accn, self._next_slow = None, 0, 0.0
        self.breath_snr_min = breath_snr_min
        self.still_hold_s, self.empty_hold_s = still_hold_s, empty_hold_s
        self.base = None                                       # (median, p99) of the motion score when empty
        self.present, self._above = False, 0
        self._cal = None
        self.state, self.motion, self.breath_bpm, self.breath_snr = "uncalibrated", 0.0, None, 0.0
        self._last_motion_t, self._last_breath_t, self._below_since = -1e9, -1e9, None
        self.history = deque(maxlen=600)                       # (t, motion) at 10 Hz for the UI

    # -- calibration --------------------------------------------------------------------------
    def calibrate(self, seconds=30.0):
        self._cal = {"left": seconds, "vals": []}
        self.state = "calibrating"

    @property
    def thresholds(self):
        if not self.base:
            return None, None
        med, p99 = self.base
        return max(1.35 * p99, 1.8 * med), max(1.1 * p99, 1.5 * med)

    # -- main ----------------------------------------------------------------------------------
    def push(self, t, amp):
        if amp is None:
            return
        self.win.append(amp)
        if self._acc is None:
            self._acc = np.zeros_like(amp)
        self._acc += amp
        self._accn += 1
        if t < self._next_slow:
            return
        self._next_slow = t + 0.1
        self.slow.append(self._acc / self._accn)
        self._acc[:], self._accn = 0, 0
        if len(self.win) < self.win.maxlen // 2:
            return
        w = np.asarray(self.win)
        self.motion = float(np.median(np.diff(w, axis=0).std(axis=0)))   # fast changes only: walking, not breathing
        self.history.append((t, self.motion))
        if self._cal is not None:
            self._cal["vals"].append(self.motion)
            self._cal["left"] -= 0.1
            if self._cal["left"] <= 0:
                v = np.asarray(self._cal["vals"])
                self.base = (float(np.median(v)), float(np.percentile(v, 99)))
                self._cal, self.state = None, "empty"
            return
        if not self.base:
            return
        self._update_state(t)

    def _update_state(self, t):
        on, off = self.thresholds
        moving = self.state == "moving"
        self._above = self._above + 1 if self.motion > on else 0
        if self._above >= 3:                                   # 0.3 s above "on" to start moving
            moving, self._below_since = True, None
        elif moving:
            if self.motion < off:
                self._below_since = self._below_since if self._below_since is not None else t
                if t - self._below_since > 3.0:                # 3 s quiet to stop
                    moving = False
            else:
                self._below_since = None
        if moving:
            self._last_motion_t, self.present = t, True
            self.state, self.breath_bpm = "moving", None
            return
        if not self.present:                                   # nobody teleports in: presence starts with motion
            self.state, self.breath_bpm = "empty", None
            return
        if t - self._last_motion_t > 8.0:                      # let the room settle before listening for breathing
            self._breathing(t)
        if t - self._last_breath_t < self.empty_hold_s or t - self._last_motion_t < self.still_hold_s:
            self.state = "still"
        else:
            self.present, self.state, self.breath_bpm = False, "empty", None

    def _breathing(self, t):
        if len(self.slow) < self.slow.maxlen * 0.8:
            return
        x = np.asarray(self.slow)
        x = x - x.mean(axis=0)
        _, _, vt = np.linalg.svd(x, full_matrices=False)
        pc = x @ vt[0]
        pc = pc - np.polyval(np.polyfit(np.arange(len(pc)), pc, 1), np.arange(len(pc)))
        spec = np.abs(np.fft.rfft(pc * np.hanning(len(pc)))) ** 2
        f = np.fft.rfftfreq(len(pc), d=0.1)
        band = (f >= 0.15) & (f <= 0.6)
        if band.sum() < 4:
            return
        sb, fb = spec[band], f[band]
        i = int(np.argmax(sb))
        self.breath_snr = float(sb[i] / (np.median(sb) + 1e-12))
        if self.breath_snr > self.breath_snr_min:
            self.breath_bpm = float(fb[i] * 60)
            self._last_breath_t = t
