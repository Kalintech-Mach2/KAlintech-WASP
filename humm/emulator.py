"""A fake HUMM: an ESP32 + router + house, simulated, speaking the real serial protocol.

The channel is a few fixed reflections (walls, furniture) plus, when someone is home, one weaker
reflection off them that has come through a wall. Walking changes that path's length by metres a
second; sitting still it only moves by breathing (~5 mm at 15 breaths/min) and a little sway.
The radio adds automatic-gain jumps and noise, then everything is squashed into int8 like the real chip.
"""
import time

import numpy as np

from .link import Link
from .protocol import P_CSI, P_STATUS, encode, csi_payload, status_payload

C = 3e8
F0 = 2.437e9                                       # Wi-Fi channel 6
FREQ = F0 + (np.arange(64) - 32) * 312.5e3
GUARD = np.r_[0, 27:38]

# (start_s, activity): a default day in the life, then it loops
SCENARIO = [(0, "empty"), (40, "walk"), (70, "still"), (130, "empty")]
LOOP_S = 170


class House:
    def __init__(self, seed=1, scenario=SCENARIO, loop_s=LOOP_S, breath_bpm=15.0, wall_loss=0.35):
        self.rng = np.random.default_rng(seed)
        r = self.rng
        self.static_a = r.uniform(0.3, 1.0, 6) * np.exp(1j * r.uniform(0, 2 * np.pi, 6))
        self.static_tau = r.uniform(10e-9, 80e-9, 6)
        self.scenario, self.loop_s = scenario, loop_s
        self.breath_hz = breath_bpm / 60.0
        self.wall_loss = wall_loss
        self.gain, self.walk_d, self.walk_v = 1.0, 6.0, 1.1
        self.sway = 0.0

    def activity(self, t):
        t = t % self.loop_s
        act = self.scenario[0][1]
        for t0, a in self.scenario:
            if t >= t0:
                act = a
        return act

    def csi(self, t, dt):
        r = self.rng
        h = (self.static_a[:, None] * np.exp(-2j * np.pi * FREQ[None, :] * self.static_tau[:, None])).sum(0)
        act = self.activity(t)
        if act == "walk":
            self.walk_d += self.walk_v * dt
            if self.walk_d > 9 or self.walk_d < 3:
                self.walk_v = -self.walk_v
            d = self.walk_d
        elif act == "still":
            self.sway = 0.995 * self.sway + r.normal(0, 0.00005)
            d = 5.2 + 0.005 * np.sin(2 * np.pi * self.breath_hz * t) + self.sway
        else:
            d = None
        if d is not None:
            h = h + self.wall_loss / max(d, 1.0) * 3 * np.exp(-2j * np.pi * FREQ * (2 * d) / C)
        if r.random() < 0.002:                       # occasional AGC step
            self.gain *= r.uniform(0.8, 1.25)
        h = h * self.gain + (r.normal(0, 0.02, 64) + 1j * r.normal(0, 0.02, 64))
        h[GUARD] = 0
        scale = 60 / max(np.abs(h).max(), 1e-6)
        q = np.empty(128, np.int8)
        q[0::2] = np.clip(np.round(h.imag * scale), -127, 127)
        q[1::2] = np.clip(np.round(h.real * scale), -127, 127)
        rssi = int(-48 - 3 * (act != "empty") + r.normal(0, 1))
        return q, rssi


class EmuLink(Link):
    """Same interface as SerialLink. fixed_dt makes it deterministic (tests)."""

    def __init__(self, seed=1, fs=100.0, speed=1.0, fixed_dt=None, **house_kw):
        super().__init__()
        self.house = House(seed=seed, **house_kw)
        self.fs, self.speed, self.fixed_dt = fs, speed, fixed_dt
        self.t, self.next_status, self._wall = 0.0, 1.0, time.monotonic()

    def _read(self):
        if self.fixed_dt is not None:
            t1 = self.t + self.fixed_dt
        else:
            now = time.monotonic()
            t1 = self.t + min(0.5, (now - self._wall) * self.speed)
            self._wall = now
        out = bytearray()
        dt = 1.0 / self.fs
        while self.t + dt <= t1:
            self.t += dt
            q, rssi = self.house.csi(self.t, dt)
            out += encode(P_CSI, csi_payload(int(self.t * 1e6), rssi, -92, q))
            if self.t >= self.next_status:
                self.next_status += 1.0
                out += encode(P_STATUS, status_payload(int(self.fs), int(self.fs), rssi, 6, True))
        return bytes(out)

    def _write(self, b):
        pass

    def _idle(self):
        if self.fixed_dt is None:
            time.sleep(0.005)

    def sim_time(self):
        return self.t
