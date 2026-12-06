# COCOON: simulators

COCOON is where the WASP grows before it's real. We simulate first, so we only buy parts the models
say we need, then compare the real thing against the simulation.

- **[flight/](flight):** the drone itself, in Python and MATLAB:
  - a 6-DOF model with motor, battery and sensor models
  - tuned control loops and a weight budget
  - a 600-run Monte Carlo test (`python3 cocoon/flight/run_tests.py`)
- **Sensor simulators**, which live with each piece of tech:
  - COMB's simulated rooms, people and lidars ([comb/](../comb))
  - SENTRY's radar ([sentry/sim.py](../sentry/sim.py))
  - the OCELLUS emulator, which speaks the real firmware's serial protocol ([ocellus/emulator.py](../ocellus/emulator.py))
