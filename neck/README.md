# NECK: sensor turret

NECK is the pan turret the senses sit on. It turns OCELLUS to sweep a room slice by slice, and
points it wherever SENTRY says to look. A wasp turns its head to look.

**Status:** the motion control is modelled, and the stepper code is written. Neither the CAD nor
the hardware exists yet.

## Design
- NEMA 17 stepper, TMC2209 driver at 1/16 microstep, 20T to 60T belt (about 0.04° per step)
- Trapezoid moves with a speed and acceleration limit, aiming 0.1 s ahead to cover delay
- A home switch at −95°

## Code
- Control model: [sentry/mount.py](../sentry/mount.py)
- Stepper firmware: core 1 of [ocellus/firmware/ocellus.ino](../ocellus/firmware/ocellus.ino)
