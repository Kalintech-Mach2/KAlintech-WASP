# ANTENNA: gesture control

ANTENNA turns hand and body gestures into drone commands. Wasps signal to each other with their
antennae; we use our hands.

**Status:** built, and tested against a simulated drone (22 tests).

- **[Gesture Studio](gesture-studio):** a web page that records and names your own hand and body
  gestures (MediaPipe) and exports them.
- **[Gesture Link](gesture-link):** recognises gestures live, checks each command against its own
  minimum confidence and hold time (requirement R11), and sends it over [CHIRP](../chirp) to a
  simulated drone (later the real one).

```
python3 antenna/gesture-link/wasp_link.py      # opens http://127.0.0.1:8000
python3 -m pytest antenna/gesture-link         # relay and simulated-drone tests
```

## What we buy
A webcam (later a Raspberry Pi Zero 2 W and camera). Everything else is ours.
