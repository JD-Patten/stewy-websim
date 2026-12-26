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
- **Self-collision checks** (`js/collision.js`): every pose the controller is about to send is checked first. The checks cover the rods reaching, the ±80° servo limit, each print-in-place ball joint tilting no more than 90° from home, and the parts colliding. The collision shapes are convex hulls fitted to the CAD (three per arm, without the boots, which only meet the floor; plus the servo cases, base, feet and head) and capsules for the rods, tested with GJK at a 1 mm clearance. The path from the last safe pose is checked in 1.5 mm / 1.5° steps, so a big jump can't pass through a collision, and the head stops at the last clear pose. The parts that would hit turn red, and **Show collision shapes** draws the shapes.
- **Ground contact:** the base is free and stands on its six TPU feet (spheres fitted to the CAD domes). The arm boots (convex hulls from the CAD) touch the floor too, so lowering the head pushes the boots down and lifts Stewy onto its arms: the start of walking. **Pin the base in place** fixes it for head-only testing. The base's own mass (printed base, electronics, wiring) is a 250 g guess.
- **Walking** (`js/v2walk.js`): Stewy V2's walker A (fast, steady, smooth; no IMU; `policies/v2_walk_a.json`) runs at 50 Hz exactly as on V2. Its network matches the PyTorch export to 2e-6, and its top-plate pose goes through V2's firmware IK with V2's geometry. The firmware angles go straight to V3's servos as *V2 angle − V2 home angle*. The two robots share the firmware's IK frames, so 0 is home and "up" is "up" on both. V2's swings of up to 88° are clamped at V3's ±80°. V2's 120° and mirror symmetry give six directions; on V3 they walk 27–32 mm/s (V2 managed 55–66 mm/s on its own body), riding on the arm boots. While it walks, the head pose (sliders, keys and moves) is an offset on the walker's top-plate pose. The walker's pose is turned into the robot's frame for the chosen direction (a 120°·k turn, conjugated, then a mirror; this matches V2's leg-permutation symmetry to 1e-15). The offset is added there and the sum goes through V2's IK. Collision checks pause while it walks.
- **V3's own gaits** (`js/gait.js`, `policies/v3_gaits.json`): forward (about 110 mm/s), backward (about 90 mm/s) and turning in place (about 58°/s). Each is a repeating head motion on a clock, with no sensors, through V3's IK. By symmetry they also walk 60° and 120° to either side. They copy the timing of V2's arm pushes and were improved by search; `rl/search/README.md` has the method. The head's motion is what moves the legs, so holding a head pose while walking slows it down a lot (a 16° yaw costs about 70% of the speed). The V2 walker above is still in the menu for comparison.
- **Two displays** (Face, in the panel): the 16×2 character LCD JD has (`js/lcd.js`) and the original dot-matrix screen. The LCD is a 1602 (HD44780 type) with a PCF8574 I2C adapter. It has 32 boxes of 5 × 8 dots and room for 8 custom shapes, so both eyes are the same picture six whole boxes apart and share the shapes. The page models the dot layout, the 8-shape limit, the 100 kHz data link (0.36 ms a byte) and slow dots. Sizes and speeds are typical 1602 datasheet values, not measured on this one. It has no liquid eyes. `firmware/stewy_lcd_eyes` is the matching ESP32 sketch; `node firmware/test/compare.mjs` checks that it draws and sends exactly what the page does. It compiles for ESP32, ESP32-S3 and Nano ESP32, and hasn't been run on the real display yet.
- **Speaker and mic** (`js/audio.js`): the speaker plays voice lines through a small-speaker filter and gives their loudness, which moves the eyes and head. The mic uses the computer's own, only to tell when someone starts and stops talking. It understands no words and records nothing.
- **Expressions** (`js/face.js`): `face.setMood()` takes neutral, happy, wide, curious or squint; `face.setGaze()` points the eyes.
- **Scenes** (`js/scene.js`, `scenes/video1.json`): a list of steps (walk to a point, turn to a place, say a line, listen for an answer, wait), each with a look, expression, tilt or nod. Scenes only ask to go to a place, through `drive()` and `face()` in `js/app.js`, so a new gait needs no change to them. The lines in `scenes/audio/` are AI-voice drafts. To reword one, edit its `text` in `scenes/video1.json` and run `scenes/make_voice.py` for its id. Without a `file`, a line is shown in the step list with no sound. Open the page with `?film` to step it frame by frame for rendering a video.
- **Animation builder** (`js/builder.js`, `js/anim.js`): a timeline for walking, head poses, moves, eyes, voice lines and "wait for me" stops. Drive him with the pad and record it as a block. `anim.js` turns an animation into six servo angles, 200 times a second, and the page plays exactly those, so the preview uses the same targets the robot gets. It checks for poses out of reach, parts touching while he stands, sudden jumps and speeds past the motor. It doesn't check for touching while he walks. He plays without knowing where he is, so distances will drift. `scenes/demo.anim.json` is the demo scene as an animation. `node v3/rl/test_anim.mjs` checks the maths.
- **Playing on the real robot** (`js/robotlink.js`): over USB, in Chrome or Edge on a computer, to an ESP32 running matching firmware. Untested on a real robot.
- **Three walks to choose from**: the current one, a fast one (`policies/v3_walk_fast.json`, from `rl/unified/found/T3.json`: about 15% faster, more power, parts kept apart), and a smoother, slower one (`policies/v3_walk_smooth.json`, from `found/H3.json`). Simulation only.
- **Readouts:** each servo's goal and actual angle, load and estimated current, the total current and power, and the head's tracking error.

## Estimates

- **Masses** from the CAD volumes: the head is 299 cm³ solid, taken as about 150 g printed (changeable in Settings), with its centre of mass 16 mm above the plate. Arms are 12 g, rods 8 g.
- **Contacts:** only the feet and boots touch the floor; the other parts don't collide in the physics. They're kept apart by the controller's checks instead.

## Updating the model

Export the assembly from Onshape as glTF, then:

```bash
cd v3/build
npm install
node build_model.mjs "<path>/skeleton.gltf"
```

That keeps the visible parts, drops the servo internals and sketch curves, names each part for the sim body it rides on (matching legs by position against the IK), and writes a Draco-compressed `models/stewy_v3.glb` (67 MB → 1.4 MB). The page decodes it with three.js's loaders in `vendor/`.

## Training (RL)

`rl/` has a handoff package for training outside the browser:
- `HANDOFF.md`: frames, conventions, limits, the servo model, estimates and a baseline,
- `stewy_v3.xml`: the MuJoCo model, with sensors,
- `stewy_v3.py`: a Python port of the IK, servo model, self-collision check, V2 walker and step loop,
- `test_stewy_v3.py`: checks the port against fixtures exported from this page's JavaScript.

Regenerate it with `node rl/export.mjs`.

## Running it

```bash
cd v3
python -m http.server 8744
```

Then open http://localhost:8744.
