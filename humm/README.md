# HUMM: Wi-Fi sensing through walls

An ESP32 listens to your router's Wi-Fi and works out whether the house is **empty**, someone is
**moving**, or someone is **still** (and roughly how fast they're breathing). It works through brick
walls, uses only the Wi-Fi you already have, and needs no camera.

> A wasp nest hums when it's alive. HUMM listens to the house the same way.

## How it works

1. The ESP32 pings the router 100 times a second, so the router keeps replying.
2. Every reply carries **CSI** (channel state information): how strongly the signal arrived on each of
   52 Wi-Fi subcarriers. Walls, furniture and people all reflect the signal and shape those numbers.
3. **Moving:** walking changes the reflections fast, so the subcarriers shimmer. HUMM measures the
   frame-to-frame change and compares it with a 30 s calibration of the empty house.
4. **Still:** a sitting chest moves ~5 mm per breath, enough to ripple the signal at 0.15-0.6 Hz. HUMM
   finds that rhythm in the last 20 s (PCA + spectrum) and reports breaths per minute.
5. Nobody can appear without moving in first, so "still" only follows "moving". That kills false alarms.

What one ESP32 **can't** do: say where in the house you are, or your pose. More receivers (the spare
antennas on a WROOM-32U, ~£4) are the next step for "which part of the house".

## Results (emulator, 12 simulated houses)

| | |
|---|---|
| empty / moving / still correct | 95-100% of the time |
| breathing rate | 15.0 /min measured for a true 15; 22 tracked within ±2.5 |
| false "someone home" in an empty house | none |

The emulator is honest about the physics (multipath, a weak through-wall reflection, automatic-gain
jumps, int8 quantisation) but it is still a simulation. Real houses will need re-tuning.

## Run it

```bash
python3 humm/server.py                 # emulator, no hardware      -> http://localhost:8003
python3 humm/server.py --serial auto   # your ESP32 over USB
python3 -m pytest humm/tests           # 8 tests
```

## Flash the ESP32 (Arduino IDE)

1. Boards Manager: install **esp32 by Espressif**. Board: **ESP32 Wrover Module**.
2. Copy `firmware/humm/humm_secrets.example.h` to `humm_secrets.h` and put in your Wi-Fi name and
   password. `humm_secrets.h` is git-ignored, so it never reaches GitHub.
3. Open `firmware/humm/humm.ino`, upload, close the Serial Monitor (the server needs the port).
4. Put the ESP32 a few metres from the router, ideally with rooms in between. Leave the house still
   for the first 30 s (calibration), or press **Calibrate** on the page later.

## Files

| file | what |
|---|---|
| `firmware/humm/humm.ino` | ESP32: Wi-Fi, 100 Hz router ping, CSI capture, framed serial stream |
| `protocol.py` | the serial packet format (same framing as OCELLUS) |
| `dsp.py` | amplitudes, motion score, calibration, breathing, the empty/moving/still logic |
| `emulator.py` | a fake house + ESP32 speaking the real protocol |
| `runner.py`, `server.py`, `web/humm.html` | the live page on port 8003 |

Only sense your own home, with the people in it knowing. HUMM uses a certified ESP32 at normal
Wi-Fi power and transmits nothing a phone doesn't.
