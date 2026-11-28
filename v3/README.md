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
- **Readouts:** each servo's goal and actual angle, load and estimated current, the total current and power, and the head's tracking error.

## Placeholders

- **Head shape:** a dome with eyes on the top plate. The eyes face +x, the front of the head. It gets replaced by the Blender model (glTF) when it's in.
- **Masses:** the top plate plus head is 180 g by default and can be changed in Settings.
- **Servo case placement:** the cases stand upright (45.2 mm length vertical, shaft 11.4 mm from the top). Each servo's horn faces its pair partner, and its case points away. Collisions between the parts aren't simulated yet.
- **Base:** fixed to the floor.

## Running it

```bash
cd v3
python -m http.server 8744
```

Then open http://localhost:8744.
