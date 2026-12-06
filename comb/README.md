# COMB: 3D room mapping

COMB builds a 3D point cloud of a room from a lidar on [NECK](../neck), measures the room, and lets you
fly through it in the browser. The comb is the structure of a wasp's nest.

**Status:** working in simulation with our own [OCELLUS](../ocellus) and three shop-bought lidars, 30 tests.
It can also take a scan live from a real OCELLUS over USB.

## What it does
- **Simulated rooms:** a house and a studio, built from furniture parts and imported Fusion 360
  models, with lidar effects:
  - noise, missed returns, glass, mirrors, flying pixels
  - a person and a dog walking around
- **Room measuring:** width, length and height straight from the point cloud
- **Scan clean-up:** each point is lined up with its neighbours along the scan line, which halves
  the typical error and keeps edges
- **Live view** of moving people and pets on the lidar

![COMB](../docs/img/comb.png)

```
python3 comb/server.py          # open http://localhost:8001
python3 comb/server.py --ocellus emulate:studio --speed 30 --autostart
python3 -m pytest comb/tests
```

## Files
- `scenes/` and `models/`: the simulated rooms
- `sensors/`: models of the bought lidars our own OCELLUS is compared against
