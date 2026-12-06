# Make vs buy

**Our rule:** if we can make it, we make it. We buy a part only when making it would mean
manufacturing a material or a chip, or would be unsafe at home. Every bought part is listed here
with the reason.

## What we make

| Tech | What we build ourselves |
|---|---|
| THORAX | all flight firmware: sensor reading, attitude estimation, control loops, failsafes, arming |
| TORNADO | motor driver and power circuits, the PCB, battery monitoring, and later our own wound brushless motors and our own motor-control (ESC) firmware |
| EXO | the frame, motor mounts and sensor mounts (Fusion 360, 3D printed) |
| ANTENNA | gesture recording, recognition, confidence gates, command relay |
| HIVE | the ground control app |
| CHIRP | the radio protocol: frame format, heartbeat, failsafe timing |
| OCELLUS | the lidar: optical layout, laser driver circuit, dot-finding firmware, calibration, scanning, range boost |
| SENTRY | the tracking software (Kalman filter, data association, threat scoring) |
| COMB | 3D mapping, room measurement, point-cloud clean-up |
| QUEEN | sensor fusion and identification |
| NECK | the turret mechanics, its motion control and homing |
| COCOON | every simulator and emulator |

## What we buy, and why

| Part | Used in | Why we don't make it |
|---|---|---|
| LiPo battery cells | TORNADO | Making lithium cells needs a factory and is a serious fire risk. We do design the battery monitoring. |
| Microcontrollers (ESP32-S3, Raspberry Pi Pico) | THORAX, OCELLUS | Making chips needs a fab. We write all the firmware on them. |
| Motion sensor (MPU-6050) and height sensor (VL53L1X) | THORAX | Silicon MEMS and sensor chips need a fab. We write the sensor fusion. |
| Line sensor chip (TSL1401) and lens | OCELLUS | A chip, and precision-ground glass. We design the optics around them. |
| Laser diode module (650 nm, Class 2, under 1 mW) | OCELLUS | Laser diodes are semiconductors. A ready-made module is also certified eye-safe, which home-made optics wouldn't be. |
| Radar module (HLK-LD2450) | SENTRY | A 24 GHz radio front end needs RF design tools and test gear we don't have. Our own radar is a long-term maybe. |
| Motors, for now (8520 coreless) | TORNADO | To get flying sooner. Our own motors are planned; see TORNADO. |
| Magnets, bearings, stator laminations, copper wire | TORNADO (own motors) | Raw materials. Winding and assembling the motor is our job. |
| Propellers | TORNADO | They need very precise balance. We may print and test our own later. |
| Stepper motor and driver chip (NEMA 17, TMC2209) | NECK | Off-the-shelf mechanics. The motion control is ours. |
| Encoder chip (AS5600) | OCELLUS, NECK | A chip. |
| Screws, filament, solder, wire | everything | Obviously. |
