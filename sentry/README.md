# SENTRY: radar tracker

SENTRY watches a room with a 24 GHz radar and keeps a track on everything that moves:
- where it is and how fast it's going
- whether it's a threat
- where to point [NECK](../neck)

Guard wasps watch the nest entrance.

**Status:** working in simulation, 24 tests.

## What it does
- **Kalman filter** per target, gated by distance and Doppler
- **Association:** matches radar reports to tracks (Hungarian algorithm with a "no match" option)
- **Confirmation:** a track needs 4 hits in 5 scans to be confirmed
- **Housekeeping:** holds tracks through out-of-view gaps, repairs broken tracks, filters clutter
- **Threat scoring** from closing speed and closest approach

![SENTRY](../docs/img/sentry.png)

```
python3 sentry/server.py        # open http://localhost:8000
python3 -m pytest sentry/tests
```

## What we buy
The HLK-LD2450 radar module. All the tracking is ours.
