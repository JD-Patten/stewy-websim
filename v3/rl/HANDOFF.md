# Stewy V3: RL handoff

This is everything needed to train policies for **Stewy V3**, a small walking robot that hasn't been built yet. The sim is the only robot for now, so treat every value marked *estimate* as something to randomise.

Stewy V3 is a Stewart platform turned into a walker. Six Feetech STS3215 servos on a base swing six 60 mm arms. 125 mm rods run from the arm tips to the top plate, which is the **head**. The robot rests on six TPU **feet** under the base. Each arm ends in a TPU **boot**. Pushing the arms down (which also lowers the head) lifts the robot off its feet onto the six boots. That push-off is what a gait uses. Stewy V2 walked the same way, with learned policies trained in Isaac Lab.

## Files (`v3/rl/`)

| File | What it is |
|---|---|
| `stewy_v3.xml` | MuJoCo model (MJCF), exported from the browser sim. Free base, six servo hinges, six rods on ball joints, head on a free joint closed by six `connect` equality constraints, contacts, and sensors. |
| `stewy_v3_meta.json` | Geometry (servo and plate anchor points, IK frames), joint and actuator names, home pose, servo spec. |
| `stewy_v3.py` | Python port of the sim. It covers the IK (`solve_ik`, `home_height`), the `STS3215Servo` model, `SelfCollision` (parts and ball joints), the `V2Walker` baseline and a `StewySim` step loop. |
| `test_stewy_v3.py` | Checks the Python against fixtures exported from the browser sim's JavaScript, then runs the physics. **Run it first:** `python test_stewy_v3.py` (needs `numpy` and `mujoco`). |
| `fixtures.json` | Reference outputs from the JavaScript: IK, collision and walker. |
| `export.mjs` | Regenerates the three files above from `v3/js/` (`node v3/rl/export.mjs`). |

Elsewhere in `v3/`:
- `models/stewy_v3.glb`: the Onshape CAD, with each part named for the body it rides on.
- `models/collision.json`: the collision hulls and contact shapes.
- `policies/v2_walk_a.json`: the V2 walker.
- `js/`: the browser sim, which is the source of truth for everything here.
- `README.md`: the sim's own notes.

A private interactive copy of the sim exists for eyeballing behaviour. Ask the user for the link.

```python
import numpy as np, stewy_v3 as S
g = S.make_geometry(); zh = S.home_height(g)            # 117.96 mm
sim = S.StewySim()
ik = S.solve_ik(g, 0, 0, zh - 10, 0, 8, 0)               # head pose -> servo angles (deg)
if ik.in_limit and S.SelfCollision(g, zh).check(0, 0, zh - 10, 0, 8, 0, ik).ok:
    sim.set_goals(np.radians(ik.angles)); sim.step(0.5)
```

## Frames and conventions

- **Base frame:** z up, origin on the plane of the servo shafts, at the centre. The **head's screen faces −x**, which is the robot's front. Its left is −y, seen from above.
- **Units:** the geometry and IK helpers use mm and degrees. The MJCF uses metres and radians.
- **Servo i is IK leg i** (`servo{i}_joint`, actuator `servo{i}`). Leg order and frames come from the firmware's IK, which is shared with V2. See "Geometry" below.
- **Servo angle:** the IK angle in that servo's firmware frame. **0 is home**, with every arm horizontal in its frame and the head 117.96 mm above the shafts. The limit is **±80°**.
  - Odd servos (1, 3, 5) are mirrored. The same sign turns an odd and an even servo opposite ways in the world, exactly as on V2.
  - MJCF joint angle = servo angle − home angle, and the home angles are all 0.
- **Head pose:** the top plate's pose in the base frame. That's `x, y, z` (mm, with z absolute) and `roll, pitch, yaw` (deg), where R = Rz(yaw)·Ry(pitch)·Rx(roll).

## Geometry (Onshape "Stewy Skeleton 1")

| Parameter | Value |
|---|---|
| Servo arm | 60 mm |
| Servo offsets (long, short) | 90, 26 mm |
| Servo Z offset | 0 mm |
| Draft angle | 10° |
| Servo Z rotation | 0° |
| Rod | 125 mm |
| Top plate offsets (long, short) | 60, 25 mm |
| Top plate Z offset | −10 mm |
| Home servo angle | 0° |
| Limit | ±80° |

Anchor points come from the firmware's `computePts`. The servo frames are `Rx(π if odd) · Ry(draft) · Rz(−120, −120, 0, 0, 120, 120)`. The feet's soles are 23.9 mm below the shaft plane. At home, the boots' soles are 23.7 mm below it, so 0.2 mm off the floor.

## Physics model

- **Timestep and solver:** 1 ms, `implicitfast`. The loop closures (`connect`) use `solref 0.002 1`.
- **Contacts:** only the floor touches the robot (contype/conaffinity bit 2).
  - **Feet:** six 12 mm spheres fitted to the CAD domes.
  - **Boots:** six convex hulls (about 200 points each) from the CAD.
  - **Friction:** 1.1 for the TPU (*estimate*), 1.0 on the floor.
  - **No part-part collision in physics.** Use `SelfCollision` as a check, penalty or termination instead (see below).
- **Masses:**

  | Part | Mass | Source |
  |---|---|---|
  | Servos | 55 g each | datasheet |
  | Base (printed body, electronics, wiring) | 250 g | *estimate* |
  | Head | 150 g | from the CAD volume at ~40% print density; centre of mass 16 mm above the plate |
  | Arms | 12 g | from CAD |
  | Rods | 8 g | from CAD |

  The total is about 0.86 kg. No battery is modelled.
- **Ball joints:** the print-in-place TPU joints are modelled as ideal ball joints with tiny damping. The real ones will add stiffness and friction (*estimate*: none modelled).

## Servo model (`STS3215Servo`, runs every 1 ms physics step)

Datasheet values at 7.4 V:
- stall torque 19.5 kg·cm (1.91 N·m),
- no-load speed 0.192 s/60° (5.45 rad/s) (corrected Dec 26; older code used 0.222),
- stall current 2.5 A, no-load current 0.15 A,
- 12-bit encoder (4096 steps per turn), gear ratio 1:345.

The model:
- **Motor:** torque = stall × (duty − ω/ω₀), clamped to ±stall.
- **Position loop:** duty = clamp(kp·error − kd·ω, ±1).
  - kp gives 100% duty at 20 steps (1.76°) of error, and kd = 0.08 per rad/s. Both are *estimates*, standing in for firmware P=32, D=32.
  - Error is measured on the quantised encoder, with a dead zone of 1 step.
- **Goal speed, acceleration and torque limit:** the servo's register equivalents. All three are off by default.
- **In the MJCF:** reflected rotor inertia (armature) 0.0062 kg·m² and gearbox friction 0.03 N·m. Both are *estimates*.
- **How the page drives it:** a controller writes goals at 100 Hz over the bus (the walker writes at 50 Hz). The servo loop runs at 1 kHz.

If you vectorise (MJX, Isaac Lab), port this equation rather than using a stiff position actuator. Its torque–speed limit and dead zone are what make gaits transfer. V2's servo model was fitted on a bench; V3's will be too, once servos arrive.

## Limits a policy must respect

1. **Reach:** `solve_ik(...).ok`. The rods must be able to reach the plate.
2. **Servo range:** ±80° (`in_limit`).
3. **Ball joints:** each rod may tilt at most **90°** from its home direction, at both the arm end and the head end.
4. **Self-collision:** `SelfCollision.check`, with 1 mm clearance.
   - Shapes are convex hulls fitted to the CAD: three per arm (hub, beam, tip), plus the servo cases, base, feet and head. Rods are 5.8 mm capsules. Pairs are tested with GJK.
   - **The boots are deliberately left out:** they only meet the floor.
   - Pairs that touch by design are skipped: an arm with its own servo, and an arm with its own rod.
   - About 13 ms per check in Python. Use it for rewards or terminations, or port it.
   - The browser checks the path between poses in 1.5 mm / 1.5° steps and stops at the first failure.

Checks 3 and 4 need a head pose. For a joint-space policy, recover the pose with forward kinematics (Newton on `solve_ik`), or read the head's pose from the sim (`StewySim.head_in_base()`, or the `head_pos` / `head_quat` sensors).

## Observations available in the MJCF

- **`imu_acc`, `imu_gyro`, `imu_quat`:** at the base's centre. *Placeholder*: V3's IMU location isn't decided. V2's IMU sat on the back-right wall, 120° from the head.
- **`servo{i}_joint_pos` / `_vel`:** read the real robot's position from the encoder quantisation (0.088°).
- **`head_pos`, `head_quat`:** the head relative to the base, for rewards. The real robot can't measure these directly.
- **No servo current.** The real STS3215 reports load and current, if you want them as observations later.
- **V2's shipped walkers used no sensors:** only a walk command and a gait clock (sin/cos at 1 s and 2 s periods, 2 s gait).

## Baseline to beat

`V2Walker` runs **Stewy V2's walker A** ("fast, steady, smooth": 63 mm/s on V2, no IMU) on V3:
- The policy runs at 50 Hz and outputs a top-plate pose: `pose_center [0, 0, 82 mm, 0, 0, 0]`, `pose_scale [20, 20, 22 mm, 25°, 15°, 20°]`, actions low-passed with α 0.314.
- That pose goes through **V2's** IK, with V2's geometry: 50 mm arms, 100 mm rods, 73/15.5 and 40/20 offsets, 15° draft.
- The servo goals are *V2 firmware angle − V2 home angle*. The frames are shared, so 0 is home and "up" is "up" on both robots. V2's swings reach 88° and get clamped at ±80°.
- `k` (0–2) and `mirror` pick one of six directions: V2's exact 120°/mirror symmetry.
- `step(offset)` adds a head-pose offset to the walking pose.

On V3 it walks **27–32 mm/s**, depending on direction, riding on the boots with the base about 68 mm up. Some directions drift into a turn, up to 30° in 4 s. It was never trained on this body; a V3-trained gait should do much better.

Measured directions, relative to the head:

| k, mirror | Heading | Speed |
|---|---|---|
| 2, 1 | 35° left | 31 mm/s |
| 2, 0 | 40° right | 27 mm/s |
| 0, 1 | 60° right | 30 mm/s |
| 0, 0 | 70° left | 32 mm/s |
| 1, 1 | 140° left | 27 mm/s |
| 1, 0 | 160° left | 28 mm/s |

## Suggested starting recipe (from V2)

V2's from-scratch walkers used these; adapt the numbers to V3's bigger geometry.

- **Action:** a top-plate pose through the IK, with no gait table. Around home (z 117.96 mm), V3's IK is the natural space; V2's pose scale is a starting point. Low-pass the actions (α ≈ 0.3 at 50 Hz).
- **Observations:** a command plus a gait clock. Add the IMU if V3 gets one.
- **Rewards:** distance or velocity along the command; penalties for drift, uneven speed, and shaking the top plate.
- **Symmetry:** V3 has V2's exact 3-fold and mirror symmetry. One walker can serve six directions through `V2Walker.world_pose`-style mapping, and V2 covered all 12 directions with three walkers.

## Speed and porting notes

- `StewySim` (one env, Python servo loop at 1 kHz) runs about **20× real time**.
- **For MJX or MuJoCo Playground:** load `stewy_v3.xml` directly and port `STS3215Servo.update` to JAX. The closed loops are plain `connect` equalities.
- **For Isaac Lab:** the closed loops need the same treatment as V2's USD articulation: a tree, plus loop-closing joints excluded from the articulation. All the geometry is in `stewy_v3_meta.json`, and the CAD parts in `models/stewy_v3.glb` are already named by body.
- **Regenerating after a design change:** edit `SKELETON` in `v3/js/robot.js` (and re-export the CAD via `v3/build/build_model.mjs` if the parts changed), run `node v3/rl/export.mjs`, then `python test_stewy_v3.py`.
