"""Python copy of firmware/ocellus/ocellus_dsp.h (for the raw view, the emulator and tests). Keep the two in step:
tests/test_ocellus.py runs both on the same frames and demands identical answers."""
import numpy as np

WEAK, TOO_WIDE, TWO_DOTS, AT_EDGE = 1, 2, 3, 4
REASONS = {0: "ok", 1: "too weak", 2: "too wide", 3: "two dots", 4: "at edge"}
SQRT_Q8 = [256, 256, 362, 443, 512]


def diff_frame(on, off, off_scale_q8=256):
    on = np.asarray(on, np.int64)
    off = np.asarray(off, np.int64)
    return np.maximum(on - ((off * off_scale_q8 + 128) >> 8), 0)


def find_dot_diff(d, saturated, min_peak, max_width=9, half_window=4, second_ratio_pct=60):
    d = np.asarray(d, np.int64)
    m = int(np.argmax(d))
    peak = int(min(d[m], 0xFFFF))
    if d[m] < min_peak:
        return 0, peak, saturated, WEAK
    if m == 0 or m == len(d) - 1:
        return 0, peak, saturated, AT_EDGE
    half = int(d[m]) // 2
    lo = hi = m
    while lo > 0 and d[lo - 1] >= half:
        lo -= 1
    while hi < len(d) - 1 and d[hi + 1] >= half:
        hi += 1
    if hi - lo + 1 > max_width:
        return 0, peak, saturated, TOO_WIDE
    mask = np.ones(len(d), bool)
    mask[max(0, lo - 2):hi + 3] = False
    second = int(d[mask].max()) if mask.any() else 0
    if second * 100 > int(d[m]) * second_ratio_pct:
        return 0, peak, saturated, TWO_DOTS
    fl = int(d[m]) // 4
    a, b = max(0, m - half_window), min(len(d) - 1, m + half_window)
    w = np.maximum(d[a:b + 1] - fl, 0)
    sw = int(w.sum())
    if sw <= 0:
        return 0, peak, saturated, WEAK
    swx = int((w * np.arange(a, b + 1)).sum())
    q6 = (swx * 64 + sw // 2) // sw
    return max(1, q6), peak, saturated, 0


def find_dot(on, off, min_peak=60, off_scale_q8=256, **kw):
    d = diff_frame(on, off, off_scale_q8)
    m = int(np.argmax(d))
    return find_dot_diff(d, bool(np.asarray(on)[m] >= 4095 - 16), min_peak, **kw)


class Binner:
    """Range boost: add faint frames together (see ocellus_dsp.h)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.n, self.sat, self.angle_sum, self.angle_first, self.acc = 0, False, 0, 0, np.zeros(128, np.int64)

    def add(self, on, off, off_scale_q8, angle16):
        if self.n == 0:
            self.acc[:] = 0
            self.angle_first = angle16
        self.acc += diff_frame(on, off, off_scale_q8)
        self.sat |= bool((np.asarray(on) >= 4095 - 16).any())
        delta = (angle16 - self.angle_first) & 0xFFFF
        self.angle_sum += delta - 0x10000 if delta >= 0x8000 else delta
        self.n += 1

    def result(self, min_peak=60):
        thr = (min_peak * SQRT_Q8[min(self.n, 4)] + 128) >> 8
        return find_dot_diff(self.acc, self.sat, thr)

    def mean_angle(self):
        q = int(self.angle_sum / self.n) if self.n else 0       # C++ integer division truncates toward 0
        return (self.angle_first + q) & 0xFFFF
