# THORAX: flight controller

THORAX is the WASP's flight controller: the firmware that reads the motion sensor, works out which way
is up, and drives the motors 500 times a second. It's named after the thorax, where a wasp's flight
muscles are.

**Status:** the control loops are designed and tuned in simulation ([COCOON](../cocoon)). The
firmware isn't written yet, because the hardware is still on the shopping list.

## What we make
- Sensor reading: MPU-6050 motion sensor, VL53L1X height sensor
- Attitude estimate: complementary filter, simulated in COCOON
- Control: angle and rate PID loops at 500 Hz, plus altitude hold
- Failsafes:
  - heartbeat lost: hold after 0.3 s, descend after 1.0 s, motors off after 3.0 s (requirement R5)
  - KILL stops the motors within 50 ms (R12)
  - arming needs a heartbeat, a level drone and a charged battery (R13)
- Receiving commands over [CHIRP](../chirp)

## What we buy
ESP32-S3 SuperMini, MPU-6050, VL53L1X. These are chips; the code on them is ours.

## Requirements
R4, R5, R7, R9, R12 and R13 in [requirements/](../requirements).
