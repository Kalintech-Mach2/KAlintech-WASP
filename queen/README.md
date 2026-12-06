# QUEEN: the brain

QUEEN fuses the senses:
- [SENTRY](../sentry)'s radar tracks point [OCELLUS](../ocellus) at each moving thing
- QUEEN then decides from the lidar shape whether it's a **person** or a **dog**, and what it's doing:
  walking, standing, sitting or lying down

The queen runs the nest.

**Status:** working in simulation, 11 tests. In the house it labels people and the dog correctly
95–98 % of the time.

## How it works
1. **Track:** the radar finds and tracks movement (SENTRY).
2. **Aim:** a scheduler shares the lidar between tracks.
3. **Spot what's new:** lidar points that aren't in COMB's empty-room map are new things.
4. **Assign:** stray "flying pixels" are filtered out, and the remaining points go to the nearest track.
5. **Label:** the height of the top of the body decides HUMAN or DOG.
6. **Feed back:** a lidar sighting keeps a weak radar track alive.

![QUEEN](../docs/img/queen.png)

```
python3 queen/server.py         # open http://localhost:8002
python3 -m pytest queen/tests
python3 queen/tools/queen_eval.py 120     # score it over several runs
```

What limits it now is hardware: the radar can't separate two bodies closer than about 0.45 m. The
details, and the experiments that didn't work, are in [docs/engineering-notes.md](../docs/engineering-notes.md).
