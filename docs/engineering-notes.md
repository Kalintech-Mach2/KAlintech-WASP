# WASP Senses

How the WASP is going to see. We're building every sense ourselves, the sensor hardware included,
and naming them after the bits of a real wasp that do the same job.

| | What it is | Why the name | Run it |
|---|---|---|---|
| **OCELLUS** | our own lidar: laser, optics, firmware, calibration | wasps have three small extra eyes on top of their head, called ocelli | `python3 ocellus/tool.py --emulate studio raw` |
| **SENTRY** | radar tracker: finds, tracks and scores anything moving | guard wasps watch the nest entrance | `python3 sentry/server.py` then open `localhost:8000` |
| **COMB** | 3D room mapping from a lidar on a pan stepper | the comb is the structure of the nest | `python3 comb/server.py` then open `localhost:8001` |
| **QUEEN** | the brain: radar aims the lidar, the lidar decides what each thing is | the queen runs the nest | `python3 queen/server.py` then open `localhost:8002` |

**Status, honestly:** everything here runs in simulation, against rooms we built in code, and none
of the hardware exists yet. OCELLUS has real firmware for a Raspberry Pi Pico. So far it has only
been tested on a laptop and through an emulator that speaks the same serial protocol, never on a
Pico. Building OCELLUS 2 is next.

| | |
|---|---|
| ![SENTRY](img/sentry.png) | ![QUEEN](img/queen.png) |
| SENTRY: radar tracking an intruder, with the mount beam following it | QUEEN: radar tracks, the lidar cued onto them, labelled HUMAN / DOG |
| ![COMB](img/comb.png) | ![OCELLUS roadmap](img/ocellus-roadmap.png) |
| COMB: a full room scan with OCELLUS 2.1 | OCELLUS 2, 2.1 and 3 scanning the same house |

## Quick start
```
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python3 -m pytest            # 75 tests, a few minutes
```

## The four parts

| | Port | Run | What it is |
|---|---|---|---|
| **SENTRY** | 8000 | `python3 sentry/server.py` | radar multi-target tracker, threat scoring, steerable mount |
| **COMB** | 8001 | `python3 comb/server.py` | 3D room scan from a 2D lidar on the pan stepper, free-fly 3D viewer |
| **QUEEN** | 8002 | `python3 queen/server.py` | SENTRY + COMB fused: the radar aims the lidar, the lidar says *what* each track is |
| **OCELLUS** | USB | `python3 ocellus/tool.py` | our own lidar: Pico firmware in `ocellus/firmware/`, calibration and scanning tools |

All four share one coordinate frame: device at the origin, x right, y forward, z up.

---

# QUEEN: radar + lidar fusion

```
radar (LD2450-class) --reports--> SENTRY tracker --tracks--> scheduler --aims--> lidar (pan stepper)
                                       ^                                            |
                                       +---- "it's a body, not clutter" <---- classifier <-- lidar points
                                                                                     ^
                                                         empty-room map (COMB) -----+  (change detection)
```

1. **Radar sim:** a 24 GHz LD2450-class radar (120°, 7 m) reports the person and the dog with noise, misses, clutter and a 3-report cap. A dog is a smaller target and gets detected less often, and anything keeping still is harder to see. Two bodies closer than about 0.45 m merge into one report.
2. **SENTRY** turns those reports into tracks T1, T2 and so on, using the same tracker as the standalone SENTRY app.
3. **Scheduler:** shares the lidar between tracks. Tracks still being checked, or not looked at for a while, go first. Click a track to lock the lidar on it.
4. **Background:** COMB maps the empty room once (cached in `.cache/`). Live points that land in an occupied map voxel are the room; everything else is *new*.
5. **Flying-pixel filter:** isolated points smeared along the beam behind an edge are dropped. Without this filter, the edge of a person 3 m away was making a dog 5 m away look 2 m tall.
6. **Classifier:** foreground points go to the nearest track, shifted back to where it was when each point was measured (using the track's velocity). The **top of the body** decides it: above 1.12 m means HUMAN (a seated adult is about 1.3 m, a sitting dog about 0.9 m). Evidence builds up as log-odds, and a label is called at 85%.
7. **Pose:** walking, standing or sitting for a person; walking, sitting or lying down for a dog. It comes from height plus radar speed.
8. **Fusion back into the radar:** if the lidar sees a body on a track, SENTRY doesn't drop that track as clutter.
9. **When the radar loses a track** and restarts it on the same body, the new track inherits the identity the lidar had built up ("T3 is T2 again: still DOG").
10. **When the radar swaps two tracks** (they passed too close), the lidar keeps seeing the wrong shape. After 3 strong looks in a row the label flips.
11. **If the lidar is aimed at a track for 3 s and sees nothing**, its label is cleared rather than guessed.

The lidar is aimed only by radar tracks, never by simulation truth. Truth is used only for the score.

## Results (`python3 queen/tools/queen_eval.py 120`, 2 min each)
These seeds (11–14) were the ones I tuned against, so treat them as optimistic. Seed 1 (house, C1, 60 s, `--headless`) scores 92 %.

| | label correct | correct when apart | has a label | time to ID human / dog |
|---|---|---|---|---|
| house, RPLIDAR C1 (4 seeds) | 95.6 – 97.7 % | 95 – 98 % | 95 – 97 % | 0.7 – 1.9 s / 2.0 – 2.4 s |
| studio, RPLIDAR C1 (4 seeds) | 83 – 87 % | 82 – 90 % | 94 – 98 % | 0.6 – 2.5 s / 0.6 – 5.6 s |
| house, Unitree L2 | 78 % | 72 % | 44 % | 0.9 s / never |

Lidar aim error (cue vs. the real body) is about 0.8° median.

### Honest limits
- **Studio:** the dog's patrol sits inside the person's path, so they're within 1.2 m of each other most of the time. The radar merges and swaps their tracks about every 5 s, and each swap costs about a second of wrong label until the lidar corrects it. The fix is a better radar (more range resolution), or using lidar clusters for association instead of radar reports.
- **Unitree L2:** mounted at 1.05 m, it can't see below about 6° down, so it never sees the dog. QUEEN clears labels rather than guessing ("lidar can't see it"). Mount it low or tilt it down.
- **C1 beyond about 5.5 m:** the 0.8° beam is about 8 cm wide at 6 m, so a head turns into flying pixels. A person sitting on the far sofa (6 m) can drop below the 1.12 m line and read as "checking", or briefly as dog.
- **Radar model:** simple. The real LD2450 is rated 6 m, but 7 m is assumed here so the far sofa is in range. Check this on real hardware.

---

---

# KAlintech OCELLUS 2: our own lidar (design + simulation)

`ocellus/sensors/ocellus_2.json` is a lidar we'd build ourselves, using **triangulation**. A 650 nm Class 2 (<1 mW) laser dot is fired out, and a TSL1401 128-pixel line sensor sits behind a 16 mm lens, 80 mm to the side. The further away the object, the more the dot's image shifts along the sensor:

    range z = f * b / x        noise  dz = z^2 * dx / (f * b)     (dx = 1/8 pixel after centroiding)

So the noise grows with **range squared**: about 6 mm at 1 m, 25 mm at 2 m and 100 mm at 4 m. Range tops out at about 5 m (2.5 m on dark surfaces). An RP2040 reads the sensor while the head spins at 5 rev/s, giving about 1,500 points/s (the table below was run at 2,000/s, before the firmware fixed the real rate). It mounts on the same pan stepper as the C1.

It shows up in COMB and QUEEN as "KALINTECH OCELLUS 2". Results (2 seeds each, 120 s):

| | label correct | has a label | time to ID human / dog |
|---|---|---|---|
| house, OCELLUS 2 | 96 – 99 % | 68 % | 0.8 – 2.0 s / 5.5 s |
| house, C1 | 96 – 98 % | 96 % | 0.7 – 1.0 s / 2.3 s |
| studio, OCELLUS 2 | 86 – 92 % | 67 – 77 % | 0.9 – 2.8 s / 5.1 – 5.7 s |

When OCELLUS 2 does call it, it's as accurate as the C1, but it's slower and half the points-per-second. It also can't reach the far sofa (6 m) or the house's back wall (7 m), so the room length reads n/a. Ways to improve it: a wider baseline (noise falls in proportion), more pixels, or a faster ADC.

## Lidar roadmap: OCELLUS 2 → OCELLUS 2.1 → OCELLUS 3 (simulated)

`python3 comb/tools/sensor_compare.py roadmap.png` draws the three side by side. All three are in COMB and QUEEN as sensors.

| | **OCELLUS 2** | **OCELLUS 2.1** | **OCELLUS 3** |
|---|---|---|---|
| How it measures | triangulation | triangulation, upgraded | time-of-flight |
| Key parts | TSL1401, 80 mm baseline, f/2.8 lens | 160 mm baseline, f/1.4 lens (4× the light), 650 nm filter, 2 MS/s ADC + DMA | pulsed 905 nm diode (kept Class 1), avalanche photodiode, TDC7200 timer |
| Points per second | 1,500 | 3,000 | 8,000 |
| Range (white / dark) | 5 / 2.5 m | 7 / 4 m | 15 / 8 m |
| Far wall at 6.5 m | **not seen** | ±9 cm | ±3 cm |
| House (true 6.00 × 7.00 × 2.50) | 5.89 × n/a × 2.50 | 6.00 × 6.94 × 2.50 | 6.00 × 7.01 × 2.50 |
| Studio (true 4.00 × 5.00 × 2.40) | 3.99 × 4.80 × 2.40 | 4.00 × 5.00 × 2.40 | 4.00 × 5.00 × 2.40 |
| QUEEN house: correct / has a label | 91–99 % / 66–69 % | 97–98 % / 84–87 % | 96–98 % / 98 % |
| Time to identify the dog | about 6 s | 2.4 s | 1–2 s |
| Full room scan | 3.8 min | 5.1 min (0.5° pan steps) | 3.9 min |
| Parts (estimate) | £55–70 | £85–110 | £120–180 |
| Hard part | optics alignment | mechanical stiffness of the wide baseline | fast analog electronics + eye-safety design |

**Notes**
- **Blind zone:** OCELLUS 2.1 and OCELLUS 3 can't see closer than about 0.3 m. Their "missing returns" (about 30%) is mostly the shelf the sensor sits on.
- **Studio:** QUEEN accuracy is held back by the radar mixing up the person and the dog, not by the lidar. A better lidar decides more often, so it also gets caught by those mix-ups more often.


## KAlintech software v2: pushing every sensor as far as code can

On by default. Untick **KAlintech software v2** in COMB (or run `comb/server.py --headless --v1`) to compare. To measure it yourself:
- `python3 comb/tools/software_gain.py house`
- `python3 ocellus/tools/ocellus_software_gain.py`, which goes through the full emulated serial path

| Upgrade | Where | What it does |
|---|---|---|
| **Range boost** | OCELLUS 2/OCELLUS 2.1/OCELLUS 3 firmware (`ocellus_dsp.h` Binner, `BIN 1-4`) | A dot too faint for one frame is added up over up to 4 frames: the signal grows 4×, the noise only 2×, so range goes up about 1.4×. It costs density out there (4 samples become 1 point). Tested C++ against Python. |
| **Scan-line clean-up** | laptop (`comb/clean.py`), every lidar | Fits each point to its neighbours along the scan line and slides it along its own beam onto that line. Keeps edges and corners. |
| **Far-target look-back** | QUEEN | For a far, still body on its own, it looks back up to 3 s for enough points. |
| **Swap check** | QUEEN | If two tracks have just passed each other and *each* now sees the other's shape, their labels are swapped back. |

### Measured gains

**Clean-up: median point error**

| Sensor | Studio before → after | House before → after |
|---|---|---|
| OCELLUS 2 | 5.7 → 2.7 mm | 5.9 → 3.0 mm |
| OCELLUS 2.1 | 4.1 → 1.9 mm | 4.9 → 2.5 mm |
| OCELLUS 3 | 14.6 → 6.9 mm | 14.9 → 7.2 mm |
| RPLIDAR C1 (bought sensor, laptop-side only) | 12.0 → 6.5 mm | 12.4 → 7.2 mm |

**Range boost (house):**
- OCELLUS 2 points beyond 5 m: 36 → 1,325 in the simulator, and 513 → 1,796 through the emulated OCELLUS 2.
- Studio length: 4.80 → 4.93 m (true 5.00 m).

**QUEEN (house, has a label):** OCELLUS 2.1 goes from 84–90% to 84–93%. The other sensors are unchanged.

### What didn't work (kept for the record)
- **Swapping labels on 1 or 2 opposite-looking views:** studio accuracy dropped from about 85% to 78–81%. Views taken just after two bodies separate are unreliable, so only the strict "both see each other's shape" version is kept. It rarely fires.
- **A 3 s look-back for every track:** about 5% worse in the studio, because points from bodies walking round corners got mixed. It now only applies to far, still, isolated bodies.

### Where code stops and hardware takes over
| Limit | Why software can't fix it | Hardware fix |
|---|---|---|
| OCELLUS 2 can't see a person on the far sofa (6 m) | Even with the range boost, a body at 6 m returns too little light (reach about 5.6 m) | OCELLUS 2.1's bigger lens, or OCELLUS 3 time-of-flight |
| Dots far apart at range | Points per second is set by the sensor readout and exposure | faster ADC + DMA (OCELLUS 2.1), more light |
| Person/dog mix-ups in the studio | The radar merges two bodies closer than about 0.45 m. The lidar only sees where it's pointed, so it can't watch both through a crossing. | Higher-resolution radar (60 GHz, wider bandwidth) or a second / 360° lidar |
| L2 can't see the dog | Its view stops 6° below horizontal | Mount it lower or tilt it down |

## OCELLUS 2 hardware + firmware

### Wiring (Raspberry Pi Pico)

| Pico pin | Goes to | Notes |
|---|---|---|
| GP26 (ADC0) | TSL1401 AO | power the TSL1401 from **3V3** so AO stays within the ADC's range; 100 nF across VDD/GND right at the chip |
| GP2 / GP3 | TSL1401 SI / CLK | |
| GP4 | laser MOSFET gate (AO3400 or 2N7000, 10 kΩ to GND) | MOSFET switches the laser's GND. Laser = **Class 2, ≤1 mW, 650 nm** |
| GP8 / GP9 | AS5600 SDA / SCL | magnet on the spinning shaft, AS5600 on the base, 1–3 mm gap |
| GP10 / GP11 | DRV8833 AIN1 / AIN2 | spin motor (N20) |
| GP13 / GP14 / GP15 | TMC2209 EN / STEP / DIR | pan stepper (NEMA 17, 1/16 step, 20T→60T belt) |
| GP16 | home switch to GND | at -95° pan |

The TSL1401 and laser are on the spinning head. The 6-wire slip ring carries 3V3, GND, SI, CLK, AO and LASER. The Pico stays on the base.

### Flash it (Mac)
```
brew install arduino-cli
arduino-cli config init
arduino-cli config add board_manager.additional_urls https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json
arduino-cli core update-index && arduino-cli core install rp2040:rp2040
arduino-cli compile --fqbn rp2040:rp2040:rpipico --output-dir build ocellus/firmware
# hold BOOTSEL while plugging the Pico in, then:
cp build/ocellus.ino.uf2 /Volumes/RPI-RP2/
```

### Bring-up, in this order
```
pip install pyserial                      # once, inside the venv
python3 ocellus/tool.py ports                  # finds /dev/cu.usbmodem...
python3 ocellus/tool.py ping                   # "OCELLUS 2 v1 ready", magnet OK?
python3 ocellus/tool.py raw                    # sensor view: focus the lens + aim until one sharp dot shows
python3 ocellus/tool.py calibrate              # white card at 0.3 ... 3 m, tape-measured
python3 ocellus/tool.py level --height 1.05    # card 1 m straight ahead; tape the laser height first
python3 ocellus/tool.py scan --out myroom      # myroom.ply opens in MeshLab/Blender/CloudCompare
python3 comb/server.py --ocellus auto         # or watch it build live in COMB
```
Add `--emulate studio --speed 40` to any of these to try them now with the pretend OCELLUS 2.

### How the firmware works (`ocellus/firmware/ocellus.ino`)
- **Core 0** reads the TSL1401 in back-to-back frames, laser **on, off, on, off**. ON minus OFF leaves only the dot, which removes lamps, windows and daylight. The OFF frame is scaled by the ratio of the two integration times so this still works when they differ slightly.
- **The dot finder** (`ocellus_dsp.h`) takes the brightest pixel, rejects it if it's too weak, too wide or there are two dots (glass or edges), then takes a centroid above 25% of the peak. On a clean simulated dot that's under 1/50 pixel. Real dots have laser speckle, so the OCELLUS 2 design assumes 1/8. The same code is tested on the laptop against a Python copy (`ocellus/dsp.py`).
- **Core 1** reads the AS5600 encoder at 1 MHz I2C. It runs the spin motor speed loop (PI + feed-forward, 50 Hz) and the pan stepper (trapezoid moves, homing). Each sample's angle is interpolated to the middle of its laser-ON exposure.
- **The PC does the maths.** Range = K / (p − p_inf), elevation = ±(encoder − zero), and the pan angle comes with every packet. Calibration lives in `ocellus_calib.json`, so you never need to reflash to recalibrate.

### Emulator results (tests/test_ocellus.py)
- **Calibration:** gets the emulator's hidden constants back to within 0.5% (K), 0.05 px (p_inf), 0.5° (encoder zero) and 1 cm (height), and detects which way it spins.
- **Studio scan:** measures 4.00 × 4.5–4.8 × 2.40 m against a true 4.0 × 5.0 × 2.4 m. The far wall (4.5 m) is where triangulation is weak.
- **Untested on real hardware:** the firmware was only compile-checked against stand-in Pico headers, so the first real compile on your Mac is its real test.

---

# COMB: 3D room scanner

```
python3 comb/server.py                     # open http://localhost:8001 , pick scene + sensor, Start scan
python3 comb/server.py --scene studio --sensor rplidar_c1 --people --autostart --speed 20
python3 comb/server.py --headless --scene house --people --ply room.ply   # scan, measure, save
python3 comb/server.py --headless --no-effects                             # an ideal sensor, to compare
python3 tests/test_comb.py                 # 19 checks
```

## Modular: scenes, sensors, models
| Folder | What | Add your own |
|---|---|---|
| `scenes/*.json` | houses: walls with doors/windows, furniture, `.obj` models, an optional walking person | copy `studio.json` and edit; it appears in the viewer's Scene list |
| `sensors/*.json` | lidar profiles: STL-19P (~£78), RPLIDAR C1, Unitree L2 (~£417) | any 2D lidar (`rotating_2d`) or 3D lidar (`spinning_3d`) |
| `models/*.obj` | 3D models, e.g. exported from Fusion 360 | Fusion: File, Export, OBJ (mm), then `{"type": "obj", "path": ..., "units": "mm"}` |

Furniture library (`comb/scenes.py`): sofa, armchair, table, chair, bookshelf (with books), tv_unit,
plant, floor_lamp, bed, desk, wardrobe, stairs, tree, person. Each can be placed, rotated and resized.
Walls: walk from `from` to `to` with the room on your right; openings are doors or (glass) windows.

## Realistic sensor behaviour (all switchable off with `--no-effects`)
| Effect | What a real lidar does | Counted in the viewer |
|---|---|---|
| Range noise | grows with distance; worse on dark surfaces | range noise (mm) |
| Dark surfaces | seen only at short range; the black TV returns patchily | missing returns |
| Grazing angle | a beam skimming a surface doesn't come back | missing returns |
| Glass | most light passes through to the garden; a little reflects off the pane | through glass |
| Mirror | the beam bounces; the lidar plots a **phantom room behind the mirror** | mirror phantoms |
| Mixed pixels | a beam clipping an edge returns a point **floating in mid-air** | flying pixels |
| Pan motor error | the stepper isn't exactly where it was told; points are slightly misplaced | |
| Person walking | leaves a **ghost trail** through the scan | person ghost |

## Live: a person and a dog on the lidar
After the map scan, the **Live** panel keeps the lidar running and shows only the last few seconds of points. Older points fade from white to red, and the map dims behind them.

- **Human:** walk, sit (on the sofa), stand (breathing, swaying, glancing round, tapping a foot), routine (cycles walk → sit → stand), off.
- **Dog:** walk (trot, tail wag), sit (panting), lie down, routine, off.
- **Live view modes:**
  - **sweep:** nods ±40° across the room.
  - **follow human / follow dog:** SENTRY's radar gives the bearing and range. The lidar nods across about 0.9 m around the target and moves with it.
  - **fixed:** one vertical slice.
- **show true bodies (sim):** draws the real meshes as wireframes so you can compare.

Results (house scene, RPLIDAR C1, 20 s, laser hits on the body):

| target | sweep | follow |
|---|---|---|
| walking person | 308 | 2,567 |
| walking dog | 227 | 1,428 |

`python3 comb/tools/body_views.py out.png` draws side views of each pose as the C1 and the L2 see them, with motion compensated using the known velocity.

What the sim shows:
- **C1 (2D on a pan):** the outline is clear when the target is still. A person walking shows as vertical stripes, which motion compensation turns back into a body.
- **Sitting:** a person on a sofa merges with the sofa. Telling them apart needs height and movement over time.
- **Unitree L2:** its field of view only reaches 6° below horizontal. Mounted at 1.05 m, it **can't see the dog at all** and cuts people off below about 0.8 m when they're close. To fix it, mount it low or tilt it down.

## How it works
A 2D lidar is mounted on its side, so each revolution measures one vertical slice. The pan stepper
turns it 0.75°, waits 0.55 s to settle, and takes 2 revolutions: 240 slices x 180° = **3 minutes,
~213,000 points**. Every beam is ray-cast against the scene's triangles: a quick bounding-box test
first, then an exact ray-triangle test (Moller-Trumbore) only for objects the ray could hit.

**Measuring from points alone** (`comb/analysis.py`): the floor and ceiling are sharp spikes in point
density that span the room (so a sofa seat can't pass as the floor). The walls are the nearest dense
surfaces in a thin band just under the ceiling, where furniture doesn't reach.

| Scene / sensor | Measured W x L x H | True |
|---|---|---|
| house, STL-19P, person walking | 6.001 x 7.000 x 2.500 m | 6 x 7 x 2.5 |
| house, RPLIDAR C1 | 6.000 x 7.001 x 2.500 m | 6 x 7 x 2.5 |
| studio, STL-19P | 4.000 x 4.992 x 2.399 m | 4 x 5 x 2.4 |
| house, Unitree L2 at shelf height | 6.000 x 7.000 x **unknown** | its view only reaches 6° below level, so it never sees the floor near it: it would need mounting higher or tilted |

**Engineering finding:** at shelf height, the £78 STL-19P on a stepper measures this room as well as
the £417 Unitree L2, and better on height. The L2's advantage is speed (5 s instead of 3 min).
Trees in the garden are invisible to both cheap lidars (dark leaves at 10 m, past their range); the
white shed at 9 m shows up through the window.

**Limits / next.** One scan position can't see behind furniture or walls (the shadows are visible).
Next: several scan positions stitched together (ICP registration), then **QUEEN**: SENTRY's live
tracks drawn inside this map, and moving people filtered out of it.

---

# SENTRY: Phase 1 (simulation)

A multi-target radar tracker with threat assessment and a steerable mount, running in simulation
first so every part can be proven before buying hardware. This is the core that the LD2450 radar,
the camera and the rocket ground station plug into in later phases.

```
python3 -m pip install numpy        # only dependency
python3 sentry/server.py            # open http://localhost:8000
```

Other devices on the same wifi (phone, a friend's laptop) can use the second address it prints.

## What it does

```
 targets ──► sensor ──► tracker ──────────► threat ──► mount ──► live dashboard
 (sim)      noisy      Kalman filter         CPA        pan       browser, SSE stream
            range/brg  gating + assignment   score      slew/acc  alerts, stats, CSV log
            clutter    confirm / delete      levels     limits
```

| Part | File | Key idea |
|---|---|---|
| Sensor model | `sentry/sim.py` | LD2450-like: 6 m, 120° view, range/bearing noise, missed detections, false alarms, max 3 reports per scan |
| Kalman filter | `sentry/kalman.py` | Constant-velocity model, state `[x y vx vy]`, Joseph-form update, polar→cartesian noise |
| Tracker | `sentry/tracker.py` | Position + Doppler gating, optimal assignment with a "no match" option, 4-of-5 confirmation, out-of-view hold, track stitching/repair, quality check |
| Assignment | `sentry/assign.py` | Hungarian algorithm (numpy only) and the tracking version with misses |
| Threat | `sentry/threat.py` | Closest point of approach (time + distance), closing speed, protected zone → score 0–100 → LOW/MEDIUM/HIGH with hysteresis and plain-English reasons |
| Mount | `sentry/mount.py` | Pan controller: P + rate feed-forward, max speed/acceleration of a NEMA 17, 100 Hz, aims 0.1 s ahead for latency, outputs stepper microsteps |
| Engine | `sentry/engine.py` | Wires it together and scores against truth: RMS error, coverage, ID changes, false tracks, time on target |
| Server | `sentry/server.py` | Python standard library only. Live stream over Server-Sent Events, commands over POST |
| Dashboard | `sentry/web/index.html` | Radar scope, threat banner, track table, mount status, performance chart, event log, alert sound |

## Results

Measured on **32 random seeds per scenario that were never used while developing** (seeds 301+),
same simulator for both versions. "v1" is the first version of this tracker; "v2" is the current one.

| Scenario | Time tested | ID changes v1 → v2 | False tracks v1 → v2 | Position error vs raw radar |
|---|---|---|---|---|
| room (2 people wandering, LD2450-like) | 320 min | 206 → **5** | 6 → **0** | 26% better |
| crossing (2 people crossing, 0.6 m apart) | 160 min | 18 → **0** | 2 → **0** | 29% better |
| intruder (walks straight at the sensor) | 160 min | 12 → **0** | 2 → **0** | 32% better |
| busy (20 m, circling drone, heavy clutter) | 40 min | 417 → 94 | 18 → 7 | 20% better |

Reproduce: `python3 sentry/server.py --headless --scenario room --duration 600 --seed 301`

### What fixed the ID changes (v1 → v2), each found by replaying the failure scan by scan
1. **Assignment bug.** Plain Hungarian assignment maximises the number of matches first, so a weak
   tentative track could force two good tracks onto each other's detections. Fixed by giving every
   track a "no match" option with a cost (`assign_with_misses`). Regression test included.
2. **Out-of-view memory.** A person leaving the 120° field of view used to be deleted after ~1 s.
   Now a track is held when the sensor *couldn't* see it, and the person keeps their ID on return.
3. **Track stitching / repair.** A held, broken or just-deleted track hands its ID to a new track that
   confirms where that target could plausibly have got to (based on where it was last *seen*, not a
   stale extrapolation). New tracks must still pass 4-of-5 confirmation, so clutter can't steal an ID.
4. **Doppler gating.** The radar measures radial speed; clutter is near 0 m/s, a walking person isn't.
   Gating on position *and* speed stops a false return that lands in the right place.
5. **Track quality.** A real target is hit ~90% of scans; a "ghost" living off clutter far less.
   Confirmed tracks hit in < 50% of their last 20 scans are dropped.
6. **No births next to a confirmed track** (0.7 m), so a lagging track can't spawn a duplicate.

### Tried and rejected (measured, didn't help)
- *Wider "second chance" gate* after a miss: let tracks grab clutter. Removed.
- *Coasting through ambiguous crossings*: helped only while bug 1 existed; afterwards it made room
  worse (26 vs 10 ID changes). Left in the code, switched off (`max_amb_scans=0`).
- *Boosting process noise after a miss*: no measurable effect. Switched off.

### Honest limits
- **Bounce vs pass.** When two people meet ~0.6 m apart and both turn back, the radar dots look the
  same as if they had walked through each other. Position + speed cannot tell these apart; that is
  every remaining room ID change (about one per hour). This is why real systems add a second sensor:
  a camera sees *which* person is which. (Phase 3.)
- **Busy scene:** the constant-velocity model can't follow a drone pulling ~6 m/s² turns. Fix: an
  IMM filter (several motion models at once). Next on the list.
- Sim changes made for realism along the way: people now walk with a smoothly drifting heading
  (v1 jittered at 2 m/s² constantly), can't physically overlap (< 0.6 m), and the crossing scenario
  passes shoulder to shoulder instead of through each other. Earlier single-seed numbers in v1 of this
  README were optimistic; everything above is multi-seed.

## Command line

```
python3 sentry/server.py --scenario crossing --port 8080
python3 sentry/server.py --headless --scenario intruder --duration 60 --csv run.csv   # log for MATLAB/Excel
python3 tests/test_sentry.py                                                          # 24 checks
python3 tools/sweep.py busy 2,4,8,16                                                  # tuning sweep
```

Dashboard keys: **space** pause, **I** spawn an intruder, **A** auto target, click a track to lock the mount on it.

## Next (Phase 1b → Phase 2)
- IMM filter (several motion models at once) so one tracker handles walkers and manoeuvring drones
- Radial speed (Doppler) in the Kalman update, not just the gate
- Simulink model of the mount loop and comparison with this Python one
- Swap `SimSensor` for a real LD2450 serial driver on the Pi: nothing else changes
