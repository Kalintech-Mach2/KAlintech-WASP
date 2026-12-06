#!/usr/bin/env python3
"""KAlintech OCELLUS 2 - our own lidar. Talk to it, calibrate it, scan with it.

    python3 ocellus/tool.py ports                       # find the Pico
    python3 ocellus/tool.py ping                        # is the firmware alive?
    python3 ocellus/tool.py raw                         # live view of the line sensor: line up the optics
    python3 ocellus/tool.py calibrate                   # white board at known distances -> range calibration
    python3 ocellus/tool.py level --height 1.05         # encoder zero, spin direction, laser height
    python3 ocellus/tool.py scan --out myroom           # full room scan -> myroom.ply / myroom.npy
    python3 comb/server.py --ocellus auto              # or watch it build in the 3D viewer

Add --emulate studio (or house) to any of these to use the pretend OCELLUS 2 (no hardware), and
--speed 40 to run the emulator 40x faster than real time.
"""
import os
import sys
_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # repo root, so 'import ocellus' works
sys.path[:] = [p for p in sys.path if os.path.abspath(p or ".") != os.path.dirname(os.path.abspath(__file__))]
sys.path.insert(0, _ROOT)

import argparse
import os
import sys
import time

import numpy as np

from ocellus.calib import Calib, DEFAULT_PATH
from ocellus.link import open_link, find_ports
from ocellus import session, dsp


def bar(frac, width=30):
    n = int(round(frac * width))
    return "█" * n + "·" * (width - n)


def cmd_ports(args):
    ports = find_ports()
    print("\n".join(ports) if ports else "no Pico-looking ports. Plugged in? (macOS: /dev/cu.usbmodem*)")


def cmd_ping(args):
    link = open_link(args.port, args.emulate, args.speed)
    link.send("PING")
    p = link.wait_for(lambda p: p["type"] == "text", 3)
    st = link.wait_for(lambda p: p["type"] == "status", 2)
    print(f"{link.port}: {p['text'] if p else 'no reply (wrong port? firmware flashed?)'}")
    if st:
        print(f"  spin {st['rev_s']:.2f} rev/s · pan {st['pan_deg']:.2f}° · mode {st['mode']} · "
              f"magnet {'OK' if st['magnet_ok'] else 'NOT FOUND (AS5600 too far from the magnet?)'}")
    link.close()


def cmd_raw(args):
    """Terminal 'oscilloscope' of the TSL1401: laser-on minus laser-off, with the found dot."""
    link = open_link(args.port, args.emulate, args.speed)
    link.send(f"SPIN {args.spin}")
    if args.emulate:
        link.send("BOARD 1.0")
        link.send("AIM 0")
    link.send("RAW")
    print("raw view: aim at a white wall/board. Ctrl+C to stop.\n")
    t_end = time.monotonic() + args.seconds if args.seconds else None
    try:
        while not t_end or time.monotonic() < t_end:
            for p in link.packets():
                if p["type"] != "frame":
                    continue
                on, off = np.array(p["on"]), np.array(p["off"])
                d = np.maximum(on - off, 0)
                q6, peak, sat, why = dsp.find_dot(on, off)
                cols = d.reshape(32, 4).max(1)
                top = max(1, cols.max())
                rows = []
                for lvl in (0.75, 0.5, 0.25, 0.05):
                    rows.append("".join("█" if v >= lvl * top else " " for v in cols))
                mark = [" "] * 32
                if q6:
                    mark[min(31, int(q6 / 64 / 4))] = "^"
                cal = Calib.load(args.calib)
                rng = cal.range_m([q6])[0] if q6 else float("nan")
                sys.stdout.write("\x1b[H\x1b[J" if not args.no_clear else "")
                print("\n".join("|" + r + "|" for r in rows))
                print(" " + "".join(mark))
                print(f" pixel {q6 / 64:6.2f}  peak {peak:5d}{' SATURATED (lower EXP)' if sat else ''}  "
                      f"{dsp.REASONS[why]:9s}  range {rng:5.2f} m  room light max {max(off):4d}")
            link._idle()
    except KeyboardInterrupt:
        pass
    link.close()


def cmd_calibrate(args):
    link = open_link(args.port, args.emulate, args.speed)
    dists = [float(x) for x in args.distances.split(",")]
    print("RANGE CALIBRATION\n Stop the head, turn it by hand so the laser hits a white board (A4 card is fine).")
    print(" Measure from the LENS to the board with a tape. Keep the board square to the beam.\n")

    def ask(d):
        if args.emulate:
            print(f"  board at {d:.2f} m (emulated)")
            return True
        s = input(f"  put the board at {d:.2f} m and press Enter (s = skip): ").strip().lower()
        return s != "s"

    calib, rows, err = session.calibrate_range(link, dists, ask=ask, calib=Calib.load(args.calib))
    print("\n  distance   pixel     spread   fitted error")
    k = 0
    for d, p, n, sd in rows:
        if p is None:
            print(f"  {d:6.2f} m   no dot seen ({n} samples)")
            continue
        print(f"  {d:6.2f} m  {p:7.2f}  ±{sd:5.3f} px  {err[k] * 1000:+7.1f} mm")
        k += 1
    print(f"\n  K = {calib.K:.3f} m·px (design 20.16)   p_inf = {calib.p_inf:.2f} px   rms {calib.rms_mm:.1f} mm")
    if abs(calib.K / 20.16 - 1) > 0.15:
        print("  ! K is >15% off the design: check the baseline (80 mm) and the lens (16 mm)")
    path = calib.save(args.calib)
    print(f"  saved {path}")
    link.close()


def cmd_level(args):
    link = open_link(args.port, args.emulate, args.speed)
    print(f"LEVEL: pan straight ahead, white board {args.board} m in front at laser height, laser {args.height} m above the floor.")
    if not args.emulate:
        input("  ready? Enter to spin up and measure: ")
    calib, info = session.level(link, args.height, Calib.load(args.calib), board_m=args.board)
    print(f"  encoder zero {calib.a0_deg:.2f}°  spin direction {calib.spin_dir:+d}  "
          f"laser height {calib.height_m:.3f} m  (from {info['points']} points)")
    if abs(calib.height_m - args.height) > 0.05:
        print(f"  ! measured height differs from your {args.height} m by {abs(calib.height_m - args.height) * 100:.0f} cm: re-check the tape, or calibrate range first")
    print(f"  saved {calib.save(args.calib)}")
    link.close()


def cmd_scan(args):
    from comb.analysis import measure_room, ply_bytes
    link = open_link(args.port, args.emulate, args.speed)
    calib = Calib.load(args.calib)
    if not calib.fitted:
        print("  (no calibration yet: using design values, expect distorted distances. run calibrate + level)")
    s = session.ScanSession(link, calib, slices=args.slices, step=args.step, start=args.start, revs=args.revs)
    t0 = time.monotonic()

    def prog(s):
        el = time.monotonic() - t0
        sys.stdout.write(f"\r  {bar(s.progress)} {100 * s.progress:5.1f}%  slice {s.done_slices}/{s.slices}  "
                         f"{s.n:,} points  {100 * s.valid / max(1, s.samples):.0f}% returns  {el:5.0f}s")
        sys.stdout.flush()
    try:
        pts = s.run(prog)
    except KeyboardInterrupt:
        s.stop()
        pts = s.points[:s.n]
        print("\n  stopped early")
    print()
    np.save(args.out + ".npy", pts)
    with open(args.out + ".ply", "wb") as f:
        f.write(ply_bytes(pts))
    m = measure_room(pts, (0.0, 0.0, calib.height_m))
    if m:
        f2 = lambda v: "?" if v is None else f"{v:.2f}"
        print(f"  room {f2(m['width'])} x {f2(m['length'])} x {f2(m['height'])} m")
    print(f"  saved {args.out}.ply ({len(pts):,} points) and {args.out}.npy")
    link.close()


def main():
    ap = argparse.ArgumentParser(description="KAlintech OCELLUS 2 lidar tool", formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__)
    ap.add_argument("--port", help="serial port (default: first Pico found)")
    ap.add_argument("--emulate", nargs="?", const="studio", help="use the pretend OCELLUS 2 in a COMB room (studio/house)")
    ap.add_argument("--speed", type=float, default=1.0, help="emulator speed-up")
    ap.add_argument("--calib", default=DEFAULT_PATH, help="calibration file")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ports")
    sub.add_parser("ping")
    r = sub.add_parser("raw"); r.add_argument("--spin", type=float, default=0); r.add_argument("--seconds", type=float)
    r.add_argument("--no-clear", action="store_true")
    c = sub.add_parser("calibrate"); c.add_argument("--distances", default="0.3,0.5,0.75,1.0,1.5,2.0,3.0")
    lv = sub.add_parser("level"); lv.add_argument("--height", type=float, default=1.05); lv.add_argument("--board", type=float, default=1.0)
    s = sub.add_parser("scan"); s.add_argument("--out", default="k2_scan"); s.add_argument("--slices", type=int, default=240)
    s.add_argument("--step", type=float, default=0.75); s.add_argument("--start", type=float, default=-90.0)
    s.add_argument("--revs", type=int, default=2)
    args = ap.parse_args()
    if args.emulate and args.calib == DEFAULT_PATH:
        args.calib = os.path.join(os.path.dirname(DEFAULT_PATH), "ocellus_calib_emulator.json")   # never mix with the real one
    {"ports": cmd_ports, "ping": cmd_ping, "raw": cmd_raw, "calibrate": cmd_calibrate, "level": cmd_level,
     "scan": cmd_scan}[args.cmd](args)


if __name__ == "__main__":
    main()
