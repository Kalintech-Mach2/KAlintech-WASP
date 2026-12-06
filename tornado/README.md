# TORNADO: power and propulsion

TORNADO is everything that turns battery power into wind: the motor drivers, the power board, and
eventually our own motors.

**Status:** designed on paper (requirement R8 and the weight budget in
[COCOON](../cocoon/flight/wasp_budget.py)). No PCB or motors built yet.

## What we make
- **Motor drivers:** one AO3400A MOSFET and an SS14 flyback diode per brushed motor, sized from
  requirement R8 (each motor under 3 A in flight, switch rated above stall current)
- **Power board:** 5 V regulator for the flight controller and battery voltage monitoring
  (requirement R13: no arming below 3.7 V)
- **Our own PCB** carrying all of the above
- **Later, our own motors:** brushless outrunners we wind ourselves from a bought stator, magnets
  and bearings, plus our own motor-control (ESC) firmware to spin them. People build these at
  home; ours will be heavier and less efficient than factory motors at first, and measuring how
  close we get is part of the project.

## What we buy
Battery cells (lithium cells need a factory), the MOSFETs and regulator chips, and for now
8520 coreless motors so we can fly sooner. For our own motors: magnets, bearings, stator
laminations and copper wire. See [MAKE-VS-BUY](../MAKE-VS-BUY.md).
