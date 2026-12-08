import numpy as np
import pytest

from humm.protocol import Decoder, encode, csi_payload, status_payload, P_CSI, P_STATUS, P_TEXT
from humm.dsp import amplitudes, VALID
from humm.emulator import EmuLink
from humm.runner import Humm


def test_protocol_roundtrip_and_resync():
    iq = (np.arange(128) % 50 - 25).astype(np.int8)
    raw = b"junk\xA5" + encode(P_CSI, csi_payload(123456, -50, -92, iq)) + encode(P_STATUS, status_payload(100, 99, -50, 6, True))
    bad = bytearray(encode(P_TEXT, b"hello"))
    bad[-1] ^= 0xFF
    d = Decoder()
    out = []
    for i in range(0, len(raw + bad), 7):                   # arrives in odd-sized chunks
        out += d.feed((raw + bytes(bad))[i:i + 7])
    assert [p["type"] for p in out] == ["csi", "status"]
    assert out[0]["ts_us"] == 123456 and out[0]["rssi"] == -50 and np.array_equal(out[0]["iq"], iq)
    assert out[1]["csi_rate"] == 100 and out[1]["connected"]
    assert d.bad >= 1


def test_amplitudes_use_52_subcarriers_and_ignore_gain():
    rng = np.random.default_rng(0)
    iq = rng.integers(-60, 60, 128).astype(np.int8)
    a = amplitudes(iq)
    assert a.shape == (52,) and len(VALID) == 52
    assert np.allclose(a, amplitudes((iq.astype(int) // 2 * 2).astype(np.int8)), atol=0.15)
    assert amplitudes(np.zeros(10, np.int8)) is None


def _run(seed, until=340):
    h = Humm(EmuLink(seed=seed, fixed_dt=0.05), auto_calibrate_s=30)
    want = {"empty": "empty", "walk": "moving", "still": "still"}
    agree = tot = 0
    bpm = []
    while h.t < until:
        h.step()
        act = h.link.house.activity(h.t)
        ph = h.t % 170
        if h.t > 32 and not any(abs(ph - b) < 12 for b in (40, 70, 130)) and ph <= 165:
            tot += 1
            agree += h.det.state == want[act]
        if act == "still" and h.det.breath_bpm:
            bpm.append(h.det.breath_bpm)
    return agree / tot, bpm


@pytest.mark.parametrize("seed", [1, 2, 5, 9])
def test_states_follow_the_house(seed):
    acc, bpm = _run(seed)
    assert acc > 0.93
    assert bpm and abs(np.median(bpm) - 15) <= 2


def test_breathing_rate_tracks_a_different_person():
    h = Humm(EmuLink(seed=3, fixed_dt=0.05, breath_bpm=22.0), auto_calibrate_s=30)
    bpm = []
    while h.t < 130:
        h.step()
        if h.link.house.activity(h.t) == "still" and h.det.breath_bpm:
            bpm.append(h.det.breath_bpm)
    assert bpm and abs(np.median(bpm) - 22) <= 2.5


def test_nobody_appears_without_moving_in():
    h = Humm(EmuLink(seed=4, fixed_dt=0.05, scenario=[(0, "empty")], loop_s=1e9), auto_calibrate_s=30)
    states = set()
    while h.t < 150:
        h.step()
        if h.t > 32:
            states.add(h.det.state)
    assert states == {"empty"}
