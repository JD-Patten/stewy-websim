# Stewy V3 sim

A from-scratch simulation of Stewy V3, for trying features before the robot is built. It runs in the browser: MuJoCo 3.14 (WebAssembly) for physics, three.js for drawing. It shares no code with the V2 sim in `../web`, so it can move to its own repo by copying this folder.

## What's in it so far

- **Geometry from the Onshape skeleton** ("Stewy Skeleton 1"), in `SKELETON` in `js/robot.js`:

  | Parameter | Value |
  |---|---|
  | Servo arm length | 60 mm |
  | Servo offsets (long, short) | 90, 26 mm |
  | Servo Z offset | 0 mm |
  | Draft angle | 10° |
  | Servo Z rotation | 0° |
  | Rod length | 125 mm |
  | Top plate offsets (long, short) | 60, 25 mm |
  | Top plate Z offset | −10 mm |
  | Home servo angle | 0° |
  | Servo limit | ±80° |

  The home pose is solved from these: the plate sits 118.0 mm above the servo shafts when every servo is at 0°. Change a value and reload; the model, IK and home pose are all rebuilt from it.
- **Six STS3215 servos at 7.4 V** (`js/servo.js`), simulated every 1 ms physics step. The datasheet gives the stall torque (1.91 N·m), no-load speed (4.72 rad/s), currents and the 4096-step encoder. The position loop, dead zone and rotor inertia are estimates until they're measured. The page also models the goal speed, acceleration and torque limit registers.
- **Head movement:** sliders for X, Y, Z, roll, pitch and yaw, plus moves (nod, shake, tilt, look around, surprise, breathe, dance, circle). A controller runs the IK and sends goal positions at the bus rate (100 Hz by default). Poses the rods can't reach, or that would take a servo past ±80°, are refused and the last pose is held. The pink outline shows the commanded pose, so you can see the servos lag behind it.
- **The Onshape assembly** (`models/stewy_v3.glb`), parented part by part to the sim bodies: each arm, its boot and ball stud ride on the servo arm, each rod on its rod, the head joints, clips and head on the head, and the base, feet and servo cases on the base. The export is already in the sim's frame, at the home pose, so nothing is hand-placed. Untick **Show the CAD model** in Settings to see the simple collision-free shapes instead.
- **Face** (`js/face.js`): an HD screen in the head's front window, drawn to look like a 56 × 25 dot-matrix display. The eyes ride on a damped spring driven by the head's simulated acceleration and tilt, so they lag behind fast moves and slide when the head rolls. They blink every few seconds and glance around now and then. Shake and Fast shake melt the eyes into a liquid (a 2D particle fluid) that splashes around the screen and pours back into the eyes when the move ends. Tick **Liquid eyes** to keep it liquid and slosh it around by moving the head.
- **Readouts:** each servo's goal and actual angle, load and estimated current, the total current and power, and the head's tracking error.

## Estimates

- **Masses** from the CAD volumes: the head is 299 cm³ solid, taken as about 150 g printed (changeable in Settings), with its centre of mass 16 mm above the plate. Arms are 12 g, rods 8 g.
- **Base:** fixed, standing on its feet. Collisions between parts, and between the arm boots and the floor, aren't simulated yet.

## Updating the model

Export the assembly from Onshape as glTF, then:

```bash
cd v3/build
npm install
node build_model.mjs "<path>/skeleton.gltf"
```

That keeps the visible parts, drops the servo internals and sketch curves, names each part for the sim body it rides on (matching legs by position against the IK), and writes a Draco-compressed `models/stewy_v3.glb` (67 MB → 1.4 MB). The page decodes it with three.js's loaders in `vendor/`.

## Running it

```bash
cd v3
python -m http.server 8744
```

Then open http://localhost:8744.
