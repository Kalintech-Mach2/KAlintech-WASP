"""Checks for the OCELLUS 2 lidar: firmware dot-finder (C++ vs Python), serial protocol, calibration,
levelling, and a whole emulated room scan.   python3 -m pytest tests/test_ocellus.py"""
import os
import shutil
import subprocess
import sys
import tempfile

import numpy as np
import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
sys.path.insert(0, ROOT)
from ocellus import protocol as P, dsp                         # noqa: E402
from ocellus.calib import Calib, fit_range                     # noqa: E402
from ocellus.link import EmuLink                               # noqa: E402
from ocellus import session                                    # noqa: E402
from comb.analysis import measure_room                   # noqa: E402

FW = os.path.join(ROOT, "ocellus", "firmware")
GXX = shutil.which("g++")


def _frames(rng, n):
    x = np.arange(128)
    for _ in range(n):
        amb = rng.uniform(100, 900) + 200 * np.sin(x / rng.uniform(5, 30) + rng.uniform(0, 6))
        off = np.clip(amb + rng.normal(0, 8, 128), 0, 4095).astype(int)
        on = amb + rng.normal(0, 8, 128)
        for _ in range(rng.integers(0, 3)):                       # 0, 1 or 2 dots
            on += rng.uniform(20, 3500) * np.exp(-0.5 * ((x - rng.uniform(-2, 130)) / rng.uniform(0.7, 4)) ** 2)
        yield np.clip(on, 0, 4095).astype(int), off


@pytest.mark.skipif(GXX is None, reason="needs g++")
def test_firmware_dot_finder_matches_python():
    harness = r'''
#include <cstdio>
#include "ocellus_dsp.h"
int main(){ uint16_t on[128], off[128]; int sc;
  while (scanf("%d", &sc) == 1) { for (int i=0;i<128;i++) scanf("%hu",&on[i]); for (int i=0;i<128;i++) scanf("%hu",&off[i]);
    ocellus::Dot d = ocellus::find_dot(on, off, ocellus::Params(), sc); printf("%u %u %d %u\n", d.centroid_q6, d.peak, d.saturated, d.reason); } }'''
    with tempfile.TemporaryDirectory() as td:
        src, exe = os.path.join(td, "h.cpp"), os.path.join(td, "h")
        open(src, "w").write(harness)
        subprocess.run([GXX, "-std=c++17", "-O1", "-I", FW, src, "-o", exe], check=True)
        rng = np.random.default_rng(3)
        frames = list(_frames(rng, 400))
        scales = rng.integers(200, 320, len(frames))
        inp = "".join(f"{s} " + " ".join(map(str, on)) + " " + " ".join(map(str, off)) + "\n" for (on, off), s in zip(frames, scales))
        out = subprocess.run([exe], input=inp, capture_output=True, text=True, check=True).stdout.split("\n")
    kinds = set()
    for (on, off), s, line in zip(frames, scales, out):
        q6, peak, sat, why = map(int, line.split())
        py = dsp.find_dot(on, off, off_scale_q8=int(s))
        assert (q6, peak, sat, why) == (py[0], py[1], int(py[2]), py[3])
        kinds.add(why)
    assert {0, 1, 3} <= kinds                                    # found dots, too weak, two dots all exercised


@pytest.mark.skipif(GXX is None, reason="needs g++")
def test_firmware_range_boost_matches_python():
    harness = r'''
#include <cstdio>
#include "ocellus_dsp.h"
int main(){ int n; while (scanf("%d", &n) == 1) { ocellus::Binner b; b.reset();
  for (int f=0; f<n; f++) { int sc, ang; uint16_t on[128], off[128]; scanf("%d %d", &sc, &ang);
    for (int i=0;i<128;i++) scanf("%hu",&on[i]); for (int i=0;i<128;i++) scanf("%hu",&off[i]); b.add(on, off, sc, uint16_t(ang)); }
  ocellus::Dot d = b.result(ocellus::Params()); printf("%u %u %d %u %u\n", d.centroid_q6, d.peak, d.saturated, d.reason, b.mean_angle()); } }'''
    from ocellus.dsp import Binner
    x = np.arange(128)
    rng = np.random.default_rng(5)
    cases = []
    for _ in range(300):
        n = int(rng.integers(1, 5))
        p0, amp, a0 = rng.uniform(3, 124), rng.uniform(15, 70), int(rng.integers(0, 65536))
        frames = []
        for f in range(n):
            off = np.clip(rng.uniform(200, 600) + rng.normal(0, 6, 128), 0, 4095).astype(int)
            on = np.clip(off + amp * np.exp(-0.5 * ((x - p0) / 1.2) ** 2) + rng.normal(0, 6, 128), 0, 4095).astype(int)
            frames.append((int(rng.integers(230, 280)), (a0 + 218 * f) & 0xFFFF, on, off))
        cases.append(frames)
    with tempfile.TemporaryDirectory() as td:
        src, exe = os.path.join(td, "b.cpp"), os.path.join(td, "b")
        open(src, "w").write(harness)
        subprocess.run([GXX, "-std=c++17", "-O1", "-I", FW, src, "-o", exe], check=True)
        inp = ""
        for fr in cases:
            inp += f"{len(fr)}\n" + "".join(f"{sc} {ang} " + " ".join(map(str, on)) + " " + " ".join(map(str, off)) + "\n"
                                         for sc, ang, on, off in fr)
        out = subprocess.run([exe], input=inp, capture_output=True, text=True, check=True).stdout.split("\n")
    found_only_by_binning = 0
    for fr, line in zip(cases, out):
        b = Binner()
        for sc, ang, on, off in fr:
            b.add(on, off, sc, ang)
        q6, peak, sat, why = b.result()
        assert tuple(map(int, line.split())) == (q6, peak, int(sat), why, b.mean_angle())
        single = dsp.find_dot(fr[0][2], fr[0][3], off_scale_q8=fr[0][0])
        found_only_by_binning += (why == 0 and single[3] == dsp.WEAK)
    assert found_only_by_binning > 30                # dots too faint for one frame that binning recovers


@pytest.mark.skipif(GXX is None, reason="needs g++")
def test_firmware_compiles_against_pico_api_stubs():
    stubs = os.path.join(os.path.dirname(__file__), "ocellus_stubs")
    r = subprocess.run([GXX, "-std=gnu++17", "-Wall", "-Wextra", "-Werror", "-fsyntax-only", "-I", stubs, "-I", FW,
                        "-x", "c++", os.path.join(FW, "ocellus.ino")], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_dot_centroid_is_subpixel_accurate():
    x = np.arange(128)
    errs = []
    rng = np.random.default_rng(1)
    for p in rng.uniform(5, 120, 300):
        off = np.full(128, 300)
        on = (300 + 2000 * np.exp(-0.5 * ((x - p) / 1.2) ** 2) + rng.normal(0, 4, 128)).astype(int)
        q6, *_ = dsp.find_dot(on, off)
        errs.append(q6 / 64 - p)
    assert np.std(errs) < 0.06 and abs(np.mean(errs)) < 0.02     # better than 1/8 pixel


def test_room_light_cancels_even_with_unequal_exposure():
    x = np.arange(128)
    lamp = 2600 * np.exp(-0.5 * ((x - 30) / 3) ** 2) + 400       # a bright lamp, much bigger than the dot
    off = lamp.astype(int)
    on = (lamp * 1.15 + 600 * np.exp(-0.5 * ((x - 80) / 1.2) ** 2)).astype(int)   # ON frame integrated 15% longer
    assert dsp.find_dot(on, off)[3] == dsp.TWO_DOTS               # without correction the lamp looks like a dot
    q6, peak, sat, why = dsp.find_dot(on, off, off_scale_q8=int(1.15 * 256))
    assert why == 0 and abs(q6 / 64 - 80) < 0.1


def test_protocol_survives_chunking_and_corruption():
    pkts = [P.encode(P.P_SAMPLES, P.samples_payload(7, -12.5, [(i * 100, 900 + i, 300, i == 3) for i in range(48)])),
            P.encode(P.P_TEXT, b"hello"),
            P.encode(P.P_SLICE_DONE, b"\x07\x00\xf0\x00")]
    bad = bytearray(pkts[1]); bad[7] ^= 0xFF                        # flip a byte: CRC must catch it
    stream = b"junk\xA5" + pkts[0] + bytes(bad) + pkts[1] + pkts[2]
    dec = P.Decoder()
    out = []
    for i in range(0, len(stream), 7):
        out += dec.feed(stream[i:i + 7])
    assert [p["type"] for p in out] == ["samples", "text", "slice_done"]
    s = out[0]
    assert s["slice"] == 7 and s["pan_deg"] == -12.5 and s["saturated"][3] and s["centroid_q6"][5] == 905
    assert dec.bad >= 1


def test_range_fit_recovers_known_constants():
    K, p_inf = 21.3, 4.7
    z = np.array([0.3, 0.5, 1, 1.5, 2, 3])
    p = p_inf + K / z
    K_fit, p_fit, err = fit_range(z, p)
    assert abs(K_fit - K) < 1e-6 and abs(p_fit - p_inf) < 1e-6 and np.abs(err).max() < 1e-9


@pytest.fixture(scope="module")
def calibrated():
    link = EmuLink("studio", seed=2, fixed_dt=0.05)
    cal, rows, err = session.calibrate_range(link, [0.3, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0], calib=Calib())
    cal, info = session.level(link, 1.05, cal)
    return link, cal


def test_calibration_finds_the_true_constants(calibrated):
    link, cal = calibrated
    t = link.dev.true
    assert abs(cal.K / t["K"] - 1) < 0.005
    assert abs(cal.p_inf - t["p_inf"]) < 0.05
    assert cal.spin_dir == t["spin_dir"]
    assert abs(((cal.a0_deg - t["a0_deg"]) + 180) % 360 - 180) < 0.5
    assert abs(cal.height_m - t["height_m"]) < 0.01
    assert cal.rms_mm < 5


def test_emulated_scan_measures_the_room(calibrated):
    link, cal = calibrated
    s = session.ScanSession(link, cal, slices=240)
    pts = s.run(timeout=120)
    assert len(pts) > 100_000 and s.done_slices == 240
    m = measure_room(pts, (0.0, 0.0, cal.height_m))
    assert abs(m["width"] - 4.0) < 0.05 and abs(m["height"] - 2.4) < 0.05
    assert m["length"] is not None and 4.3 < m["length"] < 5.2     # far wall at 4.5 m: triangulation is weak out there


def test_uncalibrated_scan_is_visibly_wrong():
    link = EmuLink("studio", seed=2, fixed_dt=0.05)
    s = session.ScanSession(link, Calib(), slices=60, step=3.0)
    pts = s.run(timeout=60)
    m = measure_room(pts, (0.0, 0.0, 1.05))
    assert m is None or m.get("height") is None or abs(m["height"] - 2.4) > 0.1    # why calibration matters
