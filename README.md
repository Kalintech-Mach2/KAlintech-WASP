# WASP

A drone where we build the technology ourselves: the flight controller, the power electronics, the
frame, the radio link, the gesture control, the ground station, and the senses, which include our
own lidar. We buy only what can't sensibly be made in a bedroom, like lithium cells, silicon chips
and magnets. The full list, with a reason for every bought part, is in [MAKE-VS-BUY.md](MAKE-VS-BUY.md).

A KAlintech project by Nick, Kalis and Ajmal.

Each piece of technology has its own folder and is named after the part of a real wasp that does
the same job.

## The technology

| | What it is | Why the name | Status |
|---|---|---|---|
| [**THORAX**](thorax) | flight controller: firmware, control loops, failsafes | a wasp's flight muscles live in its thorax | control loops designed and tuned in simulation, firmware not written |
| [**TORNADO**](tornado) | power and propulsion: motor drivers, power board, our own motors | it's what makes the wind | designed on paper, PCB and motors not started |
| [**EXO**](exo) | airframe, designed in Fusion 360 and 3D printed | the exoskeleton holds everything together | not started |
| [**ANTENNA**](antenna) | gesture control: record your own gestures, turn them into commands | wasps signal with their antennae | built, tested against a simulated drone |
| [**HIVE**](hive) | ground control app on a phone or laptop | home base | planned |
| [**CHIRP**](chirp) | the radio link: command frames, heartbeat, kill switch | short signals | protocol done, running between ANTENNA and the simulated drone |
| [**OCELLUS**](ocellus) | **our own lidar**: laser, optics, Pico firmware, calibration | wasps have three small extra eyes called ocelli | firmware and tools written and tested on an emulator, hardware next |
| [**SENTRY**](sentry) | radar tracker: finds, tracks and scores anything moving | guard wasps watch the nest entrance | working in simulation |
| [**COMB**](comb) | 3D room mapping | the comb is the structure of the nest | working in simulation, with our own lidar too |
| [**QUEEN**](queen) | the brain: radar points the lidar, lidar decides what things are | the queen runs the nest | working in simulation |
| [**HUMM**](humm) | **Wi-Fi sensing through walls**: an ESP32 reads the Wi-Fi channel and tells empty, moving or still (breathing) | a wasp nest hums when it's alive | firmware written, detector tested on an emulator, hardware next |
| [**NECK**](neck) | the turret the sensors sit on | a wasp turns its head to look | modelled, firmware written, not built |
| [**COCOON**](cocoon) | simulators and emulators for all of the above | where the wasp grows before it's real | flight sim and sensor simulators done |

**Honest status:** nothing has flown yet. Everything above runs in simulation, which is on purpose:
we simulate first so we only buy parts the models say we need. OCELLUS (our lidar) is the first
piece of hardware we're building.

| | |
|---|---|
| ![QUEEN](docs/img/queen.png) | ![OCELLUS roadmap](docs/img/ocellus-roadmap.png) |
| QUEEN: the radar's tracks point the lidar, and the lidar labels each one HUMAN or DOG | OCELLUS 2, 2.1 and 3, three versions of our lidar, scanning the same simulated house |

## How it fits together

```
 ANTENNA (gestures) --+
                      +--> CHIRP (radio) --> THORAX (flight controller) --> TORNADO (power + motors)
 HIVE (phone/laptop) -+                          ^
                                                 |  "what is around me"
 SENTRY (radar) + OCELLUS (lidar) on NECK --> QUEEN (brain) <-- COMB (3D map)

 EXO holds all of it.  COCOON simulates all of it before we build it.
```

## How we work

Requirements first ([`requirements/`](requirements), with a SysML model), then simulation (COCOON),
then build, then measure and compare with what the simulation predicted. Every big choice has a
[decision record](docs/decisions), and the [build log](docs/build-log) keeps the mistakes in, in order.
The long technical write-up for the senses, with every result and every experiment that didn't
work, is in [docs/engineering-notes.md](docs/engineering-notes.md).

## Quick start

```
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python3 -m pytest                       # 105 tests across SENTRY, COMB, QUEEN, OCELLUS, HUMM and ANTENNA
python3 queen/server.py                 # then open http://localhost:8002
```
Each folder's README has its own commands. The flight simulation runs with
`python3 cocoon/flight/run_tests.py`.

## FAQ

**Why a wasp?** Small, quick, and impossible to ignore once it's in the room.

**Does it fly yet?** Only in simulation, where there is no wind, no sensor noise and no cat.

**Why build your own lidar when you can buy one for £60?** Because the point is learning how it
works. We simulate three shop-bought lidars too, so ours has something to beat.

**Why is the repo public?** Because a build log with real mistakes in it is worth more than a
polished project that appeared from nowhere.

## Safety (the serious bit)

Props come off for every bench test. LiPo batteries are charged in a LiPo bag, on a non-flammable
surface, and never left unattended. Nobody flies it near people, pets or anything fragile until it
has been tuned. Our lidar uses an eye-safe Class 2 red laser only; we don't overpower laser diodes.
Anything that detects people is tested on ourselves and people who have agreed to it. Outdoors we
follow the CAA Drone Code.
