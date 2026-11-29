// Stewy V3 sim page: MuJoCo (WebAssembly) physics, three.js drawing, six simulated STS3215s.
import loadMujoco from "../vendor/mujoco.js";
import { SKELETON, makeGeometry, buildModel, solveIK } from "./robot.js";
import { Servo, STS3215 } from "./servo.js";
import { FaceScreen } from "./face.js";

const $ = (s) => document.querySelector(s);
const D2R = Math.PI / 180;
const JOINT = 3, BODY = 1;
const overlay = $("#overlay");
const say = (t) => { overlay.hidden = false; overlay.textContent = t; };

// ---------- head pose controls ----------
// x, y, z are offsets (mm) from the home pose; angles in degrees
const POSE_SLIDERS = [
  ["x", "X", -30, 30, 0.5, "mm"], ["y", "Y", -30, 30, 0.5, "mm"], ["z", "Z", -35, 35, 0.5, "mm"],
  ["roll", "Roll", -25, 25, 0.5, "°"], ["pitch", "Pitch", -25, 25, 0.5, "°"], ["yaw", "Yaw", -40, 40, 0.5, "°"],
];
const pose = { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 };
const sliderEls = {};
for (const [k, label, lo, hi, step, unit] of POSE_SLIDERS) {
  const row = document.createElement("div");
  row.className = "row";
  row.innerHTML = `<label>${label}</label><input type="range" min="${lo}" max="${hi}" step="${step}" value="0"><output></output>`;
  const input = row.querySelector("input"), out = row.querySelector("output");
  const show = () => { out.textContent = `${(+input.value).toFixed(1)} ${unit}`; };
  input.addEventListener("input", () => { pose[k] = +input.value; show(); });
  sliderEls[k] = { input, show, lo, hi };
  show();
  $("#pose").appendChild(row);
}
function setPose(k, v) {
  const s = sliderEls[k]; v = Math.max(s.lo, Math.min(s.hi, v));
  pose[k] = v; s.input.value = v; s.show();
}
function centre() { for (const k in pose) setPose(k, 0); }
$("#center").onclick = centre;

// ---------- moves: offsets added on top of the slider pose ----------
// each is f(t) -> partial pose; `dur` seconds, or loop until pressed again
const ease = (t) => (t <= 0 ? 0 : t >= 1 ? 1 : t * t * (3 - 2 * t));
const env = (t, dur, fade = 0.25) => Math.min(ease(t / fade), ease((dur - t) / fade));
const MOVES = {
  Nod:        { dur: 1.8, f: (t) => ({ pitch: 14 * Math.sin(2 * Math.PI * t / 0.6) * env(t, 1.8) }) },
  Shake:      { dur: 1.8, f: (t) => ({ yaw: 25 * Math.sin(2 * Math.PI * t / 0.6) * env(t, 1.8) }) },
  Tilt:       { dur: 2.0, f: (t) => ({ roll: 18 * env(t, 2.0, 0.4), z: 6 * env(t, 2.0, 0.4) }) },
  "Look around": { dur: 4.0, f: (t) => { const a = 2 * Math.PI * t / 2, e = env(t, 4.0, 0.5); return { pitch: 12 * Math.sin(a) * e, roll: 12 * Math.cos(a) * e - 12 * e * (1 - Math.min(1, t / 0.5)) }; } },
  Surprise:   { dur: 1.4, f: (t) => { const up = t < 0.12 ? ease(t / 0.12) : 1 - ease((t - 0.5) / 0.9); return { z: 28 * up, pitch: -10 * up }; } },
  Breathe:    { loop: true, f: (t) => ({ z: 6 * Math.sin(2 * Math.PI * t / 3.5), pitch: 2 * Math.sin(2 * Math.PI * t / 3.5 + 1) }) },
  Dance:      { loop: true, f: (t) => { const b = 2 * Math.PI * t / 0.5; return { z: 10 * Math.abs(Math.sin(b / 2)), roll: 10 * Math.sin(b / 2), yaw: 15 * Math.sin(b / 4), x: 8 * Math.sin(b / 2) }; } },
  Circle:     { loop: true, f: (t) => { const a = 2 * Math.PI * t / 1.6; return { x: 20 * Math.cos(a), y: 20 * Math.sin(a) }; } },
  "Fast shake": { dur: 1.2, f: (t) => ({ yaw: 20 * Math.sin(2 * Math.PI * t / 0.25) * env(t, 1.2, 0.15) }) },
};
let move = null; // {name, t0}
const moveBtns = {};
for (const name of Object.keys(MOVES)) {
  const b = document.createElement("button");
  b.textContent = name + (MOVES[name].loop ? " ↻" : "");
  b.onclick = () => startMove(name);
  moveBtns[name] = b;
  $("#moves").appendChild(b);
}
let simTime = 0;
const SPLASHY = /shake/i;  // moves that melt the eyes into liquid
function startMove(name) {
  if (move && move.name === name) { stopMove(); return; }
  stopMove();
  move = { name, t0: simTime };
  moveBtns[name].classList.add("on");
  if (SPLASHY.test(name)) screen.face.startSplash();
}
function stopMove() {
  if (move) {
    moveBtns[move.name].classList.remove("on");
    if (SPLASHY.test(move.name)) screen.face.endSplash();
  }
  move = null;
}
function moveOffset() {
  if (!move) return {};
  const m = MOVES[move.name], t = simTime - move.t0;
  if (!m.loop && t >= m.dur) { stopMove(); return {}; }
  return m.f(t);
}

// ---------- settings ----------
const settings = {};
function bindSetting(id, fmt, onChange) {
  const el = $("#" + id), out = $("#" + id + "-o");
  const upd = () => { settings[id] = +el.value; out.textContent = fmt(+el.value); };
  el.addEventListener("input", upd);
  if (onChange) el.addEventListener("change", onChange);
  upd();
}
bindSetting("rate", (v) => `${v} Hz`);
bindSetting("speed", (v) => (v ? `${v} °/s` : "max"));
bindSetting("acc", (v) => (v ? `${v} °/s²` : "max"));
bindSetting("tlim", (v) => `${v}%`);
bindSetting("mass", (v) => `${v} g`, () => rebuild());
bindSetting("slow", (v) => `${v.toFixed(2)}×`);

// ---------- servo table ----------
const rows = [];
for (let i = 0; i < 6; i++) {
  const tr = document.createElement("tr");
  tr.innerHTML = `<td>S${i + 1}</td><td></td><td></td><td><div class="bar"><i></i></div></td><td></td>`;
  $("#servos").appendChild(tr);
  const td = tr.querySelectorAll("td");
  rows.push({ goal: td[1], act: td[2], bar: td[3].querySelector("i"), amp: td[4] });
}

// ---------- three.js scene (millimetres, z up) ----------
const view = $("#view");
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(2, devicePixelRatio));
renderer.outputEncoding = THREE.sRGBEncoding;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
view.prepend(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xf6f9f5).convertSRGBToLinear();
const camera = new THREE.PerspectiveCamera(38, 1, 5, 5000);
camera.up.set(0, 0, 1);
camera.position.set(330, -300, 260);
const controls = new THREE.OrbitControls(camera, renderer.domElement);
controls.target.set(0, 0, 95);
controls.enableDamping = true;
controls.minDistance = 120; controls.maxDistance = 1500;
scene.add(new THREE.HemisphereLight(0xffffff, 0x7a9aa5, 0.75));
const sun = new THREE.DirectionalLight(0xffffff, 0.85);
sun.position.set(250, -200, 600);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
sun.shadow.bias = -0.0004;
sun.shadow.normalBias = 0.6;
Object.assign(sun.shadow.camera, { left: -250, right: 250, top: 250, bottom: -250, near: 100, far: 1500 });
scene.add(sun);
const floor = new THREE.Mesh(new THREE.PlaneGeometry(4000, 4000),
  new THREE.MeshStandardMaterial({ color: new THREE.Color(0x035772).convertSRGBToLinear(), roughness: 0.95 }));
floor.receiveShadow = true;
scene.add(floor);
const grid = new THREE.GridHelper(2000, 80, 0xf6f9f5, 0x6a98a8);
grid.rotation.x = Math.PI / 2; grid.position.z = 0.3;
grid.material.transparent = true; grid.material.opacity = 0.35;
scene.add(grid);

function partMesh(p) {
  let geo;
  const s = p.size;
  switch (p.type) {
    case "box": geo = new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]); break;
    case "sphere": geo = new THREE.SphereGeometry(s[0], 20, 14); break;
    case "ellipsoid": geo = new THREE.SphereGeometry(1, 32, 20); geo.scale(s[0], s[1], s[2]); break;
    case "cylinder": case "capsule": {
      geo = new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 24);
      if (p.axis === "x") geo.rotateZ(-Math.PI / 2); else geo.rotateX(Math.PI / 2);
      break;
    }
    case "mesh": {
      const shape = new THREE.Shape(p.mesh.poly.map((q) => new THREE.Vector2(q[0], q[1])));
      geo = new THREE.ExtrudeGeometry(shape, { depth: p.mesh.z1 - p.mesh.z0, bevelEnabled: false });
      geo.translate(0, 0, p.mesh.z0);
      break;
    }
  }
  const c = new THREE.Color(p.rgba[0], p.rgba[1], p.rgba[2]).convertSRGBToLinear();
  const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: c, roughness: 0.6, metalness: p.name.startsWith("ball") || p.name.startsWith("horn") || p.name.startsWith("boss") ? 0.6 : 0.05 }));
  mesh.position.set(...p.pos);
  mesh.castShadow = true; mesh.receiveShadow = true;
  return mesh;
}

// commanded-pose ghost: outline of the top plate and head
const ghost = new THREE.Group();
scene.add(ghost);

// ---------- face ----------
// the window in the CAD head (base frame, mm): 55 × 24.9 mm, tilted back 9.7°, facing −x
const SCREEN = { centre: [-41.9, 0, 135.4], up: [0.168, 0, 0.9858], right: [0, -1, 0], w: 54.6, h: 24.4, proud: 0.25 };
const screen = new FaceScreen(SCREEN.w, SCREEN.h);
const GU0 = -9.81 * SCREEN.up[2];   // gravity's "up" component on the screen at home
const faceMotion = { p: null, v: null, a: [0, 0, 0] };
$("#liquid").addEventListener("change", (e) => screen.face.setLiquid(e.target.checked));
// what the screen feels: gravity and its own acceleration, in its plane
function updateFace(dt) {
  const h = headId;
  const R = new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(data.xquat[4 * h + 1], data.xquat[4 * h + 2], data.xquat[4 * h + 3], data.xquat[4 * h])).elements;
  // column-major: R[0..2] is the head's x axis in the world, etc.
  const toWorld = (v) => [R[0] * v[0] + R[4] * v[1] + R[8] * v[2], R[1] * v[0] + R[5] * v[1] + R[9] * v[2], R[2] * v[0] + R[6] * v[1] + R[10] * v[2]];
  const toLocal = (v) => [R[0] * v[0] + R[1] * v[1] + R[2] * v[2], R[4] * v[0] + R[5] * v[1] + R[6] * v[2], R[8] * v[0] + R[9] * v[1] + R[10] * v[2]];
  const pl = [SCREEN.centre[0] / 1000, 0, (SCREEN.centre[2] - built.zHome) / 1000];
  const pr = toWorld(pl);
  const p = [data.xpos[3 * h] + pr[0], data.xpos[3 * h + 1] + pr[1], data.xpos[3 * h + 2] + pr[2]];
  const M = faceMotion;
  if (!M.p) { M.p = p; M.v = [0, 0, 0]; M.a = [0, 0, 0]; }
  const v = p.map((x, k) => (x - M.p[k]) / dt);
  const a = v.map((x, k) => (x - M.v[k]) / dt);
  const lp = 1 - Math.exp(-dt / 0.03);
  M.a = M.a.map((x, k) => x + (a[k] - x) * lp);
  M.p = p; M.v = v;
  const g = toLocal([0, 0, -9.81]), al = toLocal(M.a);
  const dotv = (u, w) => u[0] * w[0] + u[1] * w[1] + u[2] * w[2];
  screen.face.update(dt, { gr: dotv(g, SCREEN.right), gu: dotv(g, SCREEN.up), ar: -dotv(al, SCREEN.right), au: -dotv(al, SCREEN.up) }, GU0);
  screen.draw();
}

// ---------- physics ----------
let mujoco, model, data, built, robotGroup, bodies = [], jq = [], jv = [], headId = -1, baseId = -1;
const geo = makeGeometry(SKELETON);
const servos = Array.from({ length: 6 }, () => new Servo(STS3215));
let ikOk = true, lastGoals = [0, 0, 0, 0, 0, 0], busClock = 0, cmdPose = null;

function rebuild() {
  if (!mujoco) return;
  built = buildModel(geo, { headMass: settings.mass / 1000 });
  if (data && data.delete) data.delete();
  if (model && model.delete) model.delete();
  model = mujoco.MjModel.from_xml_string(built.xml);
  data = new mujoco.MjData(model);
  jq = built.joints.map((n) => model.jnt_qposadr[mujoco.mj_name2id(model, JOINT, n)]);
  jv = built.joints.map((n) => model.jnt_dofadr[mujoco.mj_name2id(model, JOINT, n)]);
  headId = mujoco.mj_name2id(model, BODY, "head");
  baseId = mujoco.mj_name2id(model, BODY, "base");
  // scene objects, one group per body
  if (robotGroup) scene.remove(robotGroup);
  robotGroup = new THREE.Group();
  scene.add(robotGroup);
  const groups = {};
  for (const p of built.parts) {
    if (!groups[p.body]) {
      const g = new THREE.Group();
      g.userData.id = mujoco.mj_name2id(model, BODY, p.body);
      g.userData.body = p.body;
      groups[p.body] = g; robotGroup.add(g);
    }
    const pm = partMesh(p);
    pm.userData.placeholder = true;
    groups[p.body].add(pm);
  }
  bodies = Object.values(groups);
  // ghost outline from the head's plate + shell (replaced by the CAD head once it's in)
  ghost.clear();
  const mat = new THREE.LineBasicMaterial({ color: 0xa12767, transparent: true, opacity: 0.85 });
  for (const p of built.parts.filter((q) => q.body === "head" && (q.type === "mesh" || q.type === "ellipsoid"))) {
    const m = partMesh(p);
    const e = new THREE.LineSegments(new THREE.EdgesGeometry(m.geometry, 25), mat);
    e.position.copy(m.position);
    ghost.add(e);
  }
  const note = `Skeleton: arm ${SKELETON.servoArmLength} mm, rod ${SKELETON.rodLength} mm, servo offsets ${SKELETON.servoOffset1}/${SKELETON.servoOffset2} mm, ` +
    `top offsets ${SKELETON.topOffset1}/${SKELETON.topOffset2} mm, draft ${SKELETON.draftAngle}°, limit ±${SKELETON.servoLimit}°. ` +
    `Home: plate ${built.zHome.toFixed(1)} mm above the servo shafts with every servo at ${SKELETON.homeServoAngle}°. ` +
    `Parts: the Onshape assembly (skeleton.gltf).`;
  $("#geom-note").textContent = note;
  reset();
  attachCad();
}

// ---------- CAD model (Onshape export, see build/build_model.mjs) ----------
// Each part is in the base frame at the home pose (metres). Parent it to its sim body with the
// body's home pose taken out, so it moves with the body from then on.
let cad = null;
function cadBody(name) {
  const [kind, idx] = name.split("-");
  if (kind === "arm" || kind === "boot" || kind === "armjoint") return "arm" + idx;
  if (kind === "rod") return "rod" + idx;
  if (kind === "headjoint" || kind === "clip" || kind === "head") return "head";
  if (kind === "static") return "base";
  return null;
}
function attachCad() {
  if (!cad || !robotGroup) return;
  const byBody = {};
  for (const g of bodies) byBody[g.userData.body] = g;
  const S = new THREE.Matrix4().makeTranslation(0, 0, built.baseZ).multiply(new THREE.Matrix4().makeScale(1000, 1000, 1000));
  const homeInv = (id) => new THREE.Matrix4().compose(
    new THREE.Vector3(data.xpos[3 * id] * 1000, data.xpos[3 * id + 1] * 1000, data.xpos[3 * id + 2] * 1000),
    new THREE.Quaternion(data.xquat[4 * id + 1], data.xquat[4 * id + 2], data.xquat[4 * id + 3], data.xquat[4 * id]),
    new THREE.Vector3(1, 1, 1)).invert();
  let ghostDone = false;
  for (const node of cad.children) {
    const g = byBody[cadBody(node.name)];
    if (!g) { console.warn("CAD part with no sim body:", node.name); continue; }
    const obj = node.clone();
    obj.matrixAutoUpdate = false;
    obj.matrix.copy(homeInv(g.userData.id)).multiply(S);
    obj.userData.cad = true;
    obj.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
    g.add(obj);
    if (node.name === "head") {
      if (!ghostDone) { ghost.clear(); ghostDone = true; }
      const mat = new THREE.LineBasicMaterial({ color: 0xa12767, transparent: true, opacity: 0.6 });
      obj.traverse((o) => {
        if (!o.isMesh) return;
        const e = new THREE.LineSegments(new THREE.EdgesGeometry(o.geometry, 35), mat);
        e.matrixAutoUpdate = false;
        e.matrix.copy(obj.matrix);
        ghost.add(e);
      });
    }
  }
  // the face screen sits in the head's front window
  if (byBody.head) {
    const m = screen.mesh;
    m.matrixAutoUpdate = false;
    const [cx, cy, cz] = SCREEN.centre, [ux, uy, uz] = SCREEN.up, [rx, ry, rz] = SCREEN.right;
    const nx = ry * uz - rz * uy, ny = rz * ux - rx * uz, nz = rx * uy - ry * ux;   // outward normal
    const o = SCREEN.proud;
    m.matrix.set(rx, ux, nx, cx + nx * o, ry, uy, ny, cy + ny * o, rz, uz, nz, cz - built.zHome + nz * o, 0, 0, 0, 1);
    byBody.head.add(m);
  }
  showCad();
}
function showCad() {
  const on = !!cad && $("#cad").checked;
  for (const g of bodies) for (const c of g.children) {
    if (c.userData.placeholder) c.visible = !on;
    if (c.userData.cad) c.visible = on;
  }
}
$("#cad").addEventListener("change", showCad);
function loadCad() {
  const draco = new THREE.DRACOLoader();
  draco.setDecoderPath("vendor/draco/");
  draco.setDecoderConfig({ type: "wasm" });
  const loader = new THREE.GLTFLoader();
  loader.setDRACOLoader(draco);
  return new Promise((resolve, reject) => loader.load("models/stewy_v3.glb", (gltf) => {
    cad = gltf.scene;
    cad.traverse((o) => { if (o.isMesh) o.material.side = THREE.DoubleSide; });
    resolve();
  }, undefined, reject));
}

function reset() {
  faceMotion.p = null;
  screen.face.reset();
  screen.face.setLiquid($("#liquid").checked);
  mujoco.mj_resetData(model, data);
  mujoco.mj_forward(model, data);
  servos.forEach((s) => s.reset(0));
  lastGoals = [0, 0, 0, 0, 0, 0];
  busClock = 0; simTime = 0;
}

// the controller: target pose -> IK -> goal positions over the bus
function busTick() {
  const off = moveOffset();
  const p = {};
  for (const k in pose) p[k] = pose[k] + (off[k] || 0);
  const ik = solveIK(geo, { x: p.x, y: p.y, z: built.zHome + p.z, roll: p.roll, pitch: p.pitch, yaw: p.yaw });
  ikOk = ik.inLimit;
  if (ikOk) {
    lastGoals = ik.angles.map((a, i) => (a - built.homeAngles[i]) * D2R);
    lastGoals.forEach((g, i) => servos[i].command(g));
    cmdPose = p;
  } else if (!ik.ok) setIk(false, "Out of reach: the rods can't get there. Holding the last pose.");
  else setIk(false, `Past the ±${SKELETON.servoLimit}° servo limit. Holding the last pose.`);
  if (ikOk) setIk(true, "IK ok");
}
let ikText = "";
function setIk(ok, text) {
  if (text === ikText) return;
  ikText = text;
  $("#ik").textContent = text; $("#ik").classList.toggle("bad", !ok);
}

function physicsStep() {
  const dt = model.opt.timestep;
  const spd = settings.speed * D2R, acc = settings.acc * D2R, tl = settings.tlim / 100;
  const qpos = data.qpos, qvel = data.qvel, ctrl = data.ctrl;
  for (let i = 0; i < 6; i++) ctrl[i] = servos[i].update(qpos[jq[i]], qvel[jv[i]], dt, spd, acc, tl);
  mujoco.mj_step(model, data);
  simTime += dt;
  busClock -= dt;
  if (busClock <= 0) { busTick(); busClock += 1 / settings.rate; }
}

// ---------- keys ----------
const held = new Set();
addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT" && e.target.type !== "checkbox" && e.target.type !== "range") return;
  const k = e.key.toLowerCase();
  if (k === "c") centre();
  else if (k === "r") reset();
  else if (["arrowleft", "arrowright", "arrowup", "arrowdown", "q", "e", "w", "s"].includes(k)) { held.add(k); e.preventDefault(); }
});
addEventListener("keyup", (e) => held.delete(e.key.toLowerCase()));
addEventListener("blur", () => held.clear());
function applyKeys(dt) {
  const r = 40 * dt, m = 40 * dt; // deg/s, mm/s
  if (held.has("arrowleft")) setPose("yaw", pose.yaw + r);
  if (held.has("arrowright")) setPose("yaw", pose.yaw - r);
  if (held.has("arrowup")) setPose("pitch", pose.pitch - r);
  if (held.has("arrowdown")) setPose("pitch", pose.pitch + r);
  if (held.has("q")) setPose("roll", pose.roll - r);
  if (held.has("e")) setPose("roll", pose.roll + r);
  if (held.has("w")) setPose("z", pose.z + m);
  if (held.has("s")) setPose("z", pose.z - m);
}

// ---------- drawing ----------
const q = new THREE.Quaternion();
function draw() {
  const xp = data.xpos, xq = data.xquat;
  for (const g of bodies) {
    const id = g.userData.id;
    g.position.set(xp[3 * id] * 1000, xp[3 * id + 1] * 1000, xp[3 * id + 2] * 1000);
    g.quaternion.set(xq[4 * id + 1], xq[4 * id + 2], xq[4 * id + 3], xq[4 * id]);
  }
  ghost.visible = $("#ghost").checked && !!cmdPose;
  if (cmdPose) {
    ghost.position.set(cmdPose.x, cmdPose.y, built.baseZ + built.zHome + cmdPose.z);
    ghost.rotation.set(cmdPose.roll * D2R, cmdPose.pitch * D2R, cmdPose.yaw * D2R, "ZYX");
  }
}
let uiClock = 0;
function updateUi() {
  let amps = 0;
  for (let i = 0; i < 6; i++) {
    const s = servos[i], r = rows[i];
    const actual = data.qpos[jq[i]] + built.homeAngles[i] * D2R;
    r.goal.textContent = ((s.goal / D2R) + built.homeAngles[i]).toFixed(1);
    r.act.textContent = (actual / D2R).toFixed(1);
    const L = s.load;
    r.bar.style.left = (L >= 0 ? 50 : 50 + 50 * L) + "%";
    r.bar.style.width = (50 * Math.abs(L)) + "%";
    r.bar.classList.toggle("hot", Math.abs(L) > 0.8);
    r.amp.textContent = s.current.toFixed(2);
    amps += s.current;
  }
  $("#tot-current").textContent = `total ${amps.toFixed(2)} A`;
  $("#tot-power").textContent = `${(amps * 7.4).toFixed(1)} W at 7.4 V`;
  // head tracking error: commanded vs simulated pose
  if (cmdPose) {
    const h = headId, b = 3 * h;
    const want = new THREE.Vector3(cmdPose.x, cmdPose.y, built.zHome + cmdPose.z);
    const got = new THREE.Vector3(data.xpos[b] * 1000, data.xpos[b + 1] * 1000, data.xpos[b + 2] * 1000 - built.baseZ);
    const qw = new THREE.Quaternion().setFromEuler(new THREE.Euler(cmdPose.roll * D2R, cmdPose.pitch * D2R, cmdPose.yaw * D2R, "ZYX"));
    const qg = new THREE.Quaternion(data.xquat[4 * h + 1], data.xquat[4 * h + 2], data.xquat[4 * h + 3], data.xquat[4 * h]);
    $("#hud").textContent = `t ${simTime.toFixed(1)} s · head error ${want.distanceTo(got).toFixed(1)} mm, ${(qw.angleTo(qg) / D2R).toFixed(1)}°`;
  }
}

function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  renderer.setSize(w, h, false);
  camera.aspect = w / h; camera.updateProjectionMatrix();
}
addEventListener("resize", resize);

let last = performance.now();
function frame(now) {
  const dt = Math.min(0.05, (now - last) / 1000);
  last = now;
  applyKeys(dt);
  const steps = Math.round((dt * settings.slow) / model.opt.timestep);
  for (let k = 0; k < steps; k++) physicsStep();
  if (steps > 0) updateFace(steps * model.opt.timestep);
  draw();
  uiClock -= dt;
  if (uiClock <= 0) { updateUi(); uiClock = 0.1; }
  controls.update();
  renderer.render(scene, camera);
  requestAnimationFrame(frame);
}

async function fetchWasm() {
  const r = await fetch("vendor/mujoco.wasm.gz");
  if (!r.ok) throw new Error(`vendor/mujoco.wasm.gz: HTTP ${r.status}`);
  return new Response(r.body.pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
}

async function main() {
  if (!window.THREE) throw new Error("three.js did not load (the CDN was blocked or offline).");
  if (matchMedia("(min-width: 761px)").matches) $("#settings").open = true;
  say("Loading the physics engine…");
  const wasmBinary = await fetchWasm();
  mujoco = await loadMujoco({ wasmBinary });
  rebuild();
  say("Loading the model…");
  try { await loadCad(); attachCad(); } catch (e) { console.warn("CAD model failed to load; showing simple shapes", e); }
  overlay.hidden = true;
  resize();
  requestAnimationFrame(frame);
  window.stewy = { camera, controls, face: screen.face, get model() { return model; }, get data() { return data; }, mujoco, servos, pose, setPose, startMove, get built() { return built; } };
}
main().catch((e) => { console.error(e); overlay.classList.add("error"); say("Couldn't start: " + e.message); });
