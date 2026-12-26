# Stewy V3: one walk for every direction, and jump tests (Dec 26, 2026)

Simulation only. Nothing here has run on a real robot.

**The walk** (`rule.py`, played in the page by `js/unified.js` from `policies/v3_walk.json`). Steering is (forward, left, turn), any mix. Each leg sees it from its own place on the body and plays
`down-angle = fade(|steer|) * (A + along*B + across*C + turn*D)`, where A to D are four short waves on one shared clock and the two legs of each pair are half a cycle apart. 36 wave numbers and a few for the rhythm. Send goals at 200 Hz: 50 Hz costs about 60% more motor power.

**How it was found.** Lining up the three Dec 25 gaits in time and in each leg's own frame, their shared leg motion correlates 0.94 to 0.98. One rule fitted to all three matched them to 1.1 degrees, then CMA-ES improved it on courses that change direction, with slippery, heavy and weak-motor versions (`search.py`, `course.py`).

| Tried | Result |
|---|---|
| Shared rule with 12 terms per leg | 17 after 8 min |
| **Shared rule with 4 terms** | **25 after 8 min, 32 after 18 min: kept** |
| Wave running round the body, legs of a pair in step | 5, dropped |
| Same rule pushed for speed | +10% speed for +45% power, dropped |
| Final polish, half the tests on C046 motors | `found/F.json`, in use |

**Files.** `sim.c` + `core.py` fast rollouts with power, slip, shake and clearance; `compare.py` old gaits against new; `jump.py` jump tests; `export.py` writes the page's walk.

    pip install mujoco cma numpy
    PYTHONPATH=. python search.py found/new.json 10 1 x0=found/F.json mask=0,1,2,3 h=.001 co=full s0=.1
    PYTHONPATH=. python export.py found/new.json 80 56

**Estimates to check on the bench:** masses, friction, servo loop gains, motor inertia (0.0062 kg m2 at 1:345), and ball joints modelled with no stiffness. In random driving, parts come within 0.5 mm of overlapping or slightly overlap at worst.
