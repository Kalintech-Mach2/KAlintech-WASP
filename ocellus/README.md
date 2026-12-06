# OCELLUS: our own lidar

OCELLUS is a laser rangefinder that spins to scan a vertical slice, mounted on [NECK](../neck) to
sweep a whole room. Wasps have three small extra eyes on top of their head, called ocelli.

**Status:** firmware, calibration and scanning tools are written and tested against an emulator
that speaks the exact same serial protocol. The hardware is being bought now. The firmware has only
been compile-checked against stand-in Pico headers, so its first real build is still ahead.

## How it measures (OCELLUS 2)
- A red dot laser (650 nm, Class 2) shines out.
- 80 mm to the side, a 16 mm lens images the dot onto a 128-pixel line sensor (TSL1401).
- The further away the target, the less the dot shifts along the sensor: `range = K / (pixel − p_inf)`.
  That's triangulation, the same principle as the original robot-vacuum lidars.
- A Raspberry Pi Pico reads the sensor with the laser flashing on and off. Subtracting the two
  frames cancels room light.
- An AS5600 magnetic encoder gives the spin angle.

## Versions (simulated, same house)
| | OCELLUS 2 | OCELLUS 2.1 | OCELLUS 3 |
|---|---|---|---|
| How it measures | triangulation | triangulation, 160 mm baseline, f/1.4 lens, fast ADC | our own time-of-flight board |
| Points per second | 1,500 | 3,000 | 8,000 |
| Far wall at 6.5 m | not seen | ±9 cm | ±3 cm |
| Parts (estimate) | £55–70 | £85–110 | £120–180 |

![roadmap](../docs/img/ocellus-roadmap.png)

## Run it
```
python3 ocellus/tool.py --emulate studio --speed 20 calibrate   # try everything with the pretend one
python3 ocellus/tool.py ping | raw | calibrate | level | scan    # with the real one on USB
python3 comb/server.py --ocellus auto                           # watch a real scan build in COMB
python3 -m pytest ocellus/tests                                 # firmware C++ vs Python, protocol, calibration, full scan
```

## Files
- `firmware/`: Pico firmware. `ocellus_dsp.h` is the dot finder and range boost, plain C++ tested on a laptop.
- `protocol.py`, `calib.py`, `geometry.py`, `session.py`: the laptop side
- `emulator.py`: the pretend OCELLUS
- `sensors/`: simulation models of OCELLUS 2, 2.1 and 3

The wiring, flashing steps, bring-up order and all results are in
[docs/engineering-notes.md](../docs/engineering-notes.md).
