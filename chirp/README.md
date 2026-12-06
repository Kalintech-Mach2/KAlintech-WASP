# CHIRP: the radio link

CHIRP is how commands reach the drone: short, checked messages with a heartbeat that keeps
proving the link is alive.

**Status:** the protocol is defined and running between [ANTENNA](../antenna) and the simulated
drone. The drone side lives in [THORAX](../thorax) and isn't written yet.

## The protocol
- **Frame:** every command is two bytes, `[code, code XOR 0xFF]`. The drone throws away any frame
  whose second byte isn't the inverse of the first.
- **Heartbeat:** `0x01`, 10 times a second.
- **If the heartbeat stops:** the drone holds after 0.3 s, descends at 0.2 m/s after 1.0 s, and turns
  the motors off after 3.0 s or on touchdown (requirement R5).
- **KILL (`0xE0`):** the only instant stop, sent as a burst of 5 identical frames.
- **Command codes:**

| Code | Command |
|---|---|
| `0x10` | TAKEOFF |
| `0x11` | LAND |
| `0x20` | HOVER_LOW |
| `0x30` / `0x31` | NUDGE_FWD / NUDGE_BACK |
| `0x40` | YAW_360 |
| `0x50` / `0x51` | FOLLOW_ON / FOLLOW_OFF |

  The full table is [wasp-command-table.json](../antenna/gesture-link/wasp-command-table.json).
- **Transport:** UDP over Wi-Fi for now.
- **Next:** a sequence byte so repeated frames can be ignored.
