// Stewy V3 sim page: MuJoCo (WebAssembly) physics, three.js drawing, six simulated STS3215s.
import loadMujoco from "../vendor/mujoco.js";
import { SKELETON, makeGeometry, buildModel, solveIK } from "./robot.js";
import { Servo, STS3215, VERSIONS } from "./servo.js";
import { FaceScreen } from "./face.js";
import { LcdScreen } from "./lcd.js";
import { SelfCollision, PART_LABEL } from "./collision.js";
import { V2Walker } from "./v2walk.js";
import { GaitWalker } from "./gait.js";
import { UnifiedWalker } from "./unified.js";
import { Jumper } from "./jump.js";
import { Speaker, Mic } from "./audio.js";
import { ScenePlayer } from "./scene.js";
import { buildSet } from "./set.js";
import { MOVES } from "./anim.js";
import { animRobot } from "./animrobot.js";
import { makeBuilder } from "./builder.js";

const $ = (s) => document.querySelector(s);
const D2R = Math.PI / 180;
const JOINT = 3, BODY = 1;
const overlay = $("#overlay");
const say = (t) => { overlay.hidden = false; overlay.textContent = t; };

// ---------- head pose controls ----------
// x, y, z are offsets (mm) from the home pose; angles in degrees
const POSE_SLIDERS = [
  ["x", "X", -60, 60, 0.5, "mm"], ["y", "Y", -60, 60, 0.5, "mm"], ["z", "Z", -60, 70, 0.5, "mm"],
  ["roll", "Roll", -45, 45, 0.5, "°"], ["pitch", "Pitch", -45, 45, 0.5, "°"], ["yaw", "Yaw", -70, 70, 0.5, "°"],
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
// the moves themselves are in anim.js, shared with the animation builder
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
$("#pin").addEventListener("change", () => rebuild());
// servo version and body weight: what the jump tests are about
let version = "C001";
bindSetting("weight", (v) => `${v} g`, () => rebuild());
$("#version").addEventListener("change", (e) => { version = e.target.value; servos.forEach((s) => { s.s = VERSIONS[version]; }); rebuild(); });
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
// the second display: a 16×2 character LCD behind the same window. Both draw the same face
const lcd = new LcdScreen(SCREEN.w, SCREEN.h);
let display = "lcd";
function setDisplay(name) {
  display = name;
  const f = screen.face, isLcd = name === "lcd";
  f.canMelt = !isLcd; f.blinkTime = isLcd ? 0.42 : 0.16;       // a fast blink never shows on slow dots
  if (isLcd) { f.setLiquid(false); f.reset(); $("#liquid").checked = false; }
  $("#liquid").disabled = isLcd;
  screen.mesh.material.map = isLcd ? lcd.texture : screen.texture;
  document.querySelectorAll("#display button").forEach((b) => { const on = b.dataset.d === name; b.classList.toggle("on", on); b.setAttribute("aria-pressed", on); });
  $("#lcd-info").hidden = !isLcd; $("#dots-info").hidden = isLcd;
  if (isLcd) lcd.draw(); else screen.draw();
}
document.querySelectorAll("#display button").forEach((b) => b.addEventListener("click", () => setDisplay(b.dataset.d)));
document.querySelectorAll("#moods button").forEach((b) => b.addEventListener("click", () => screen.face.setMood(b.dataset.m)));
setDisplay(display);
const GU0 = -9.81 * SCREEN.up[2];   // gravity's "up" component on the screen at home
const faceMotion = { sum: new Float64Array(6), n: 0, acc: null };
$("#liquid").addEventListener("change", (e) => screen.face.setLiquid(e.target.checked));
// what the screen feels: gravity and its own acceleration, in its plane
function updateFace(dt) {
  const h = headId, M = faceMotion;
  if (!M.n) return;
  const R = new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(data.xquat[4 * h + 1], data.xquat[4 * h + 2], data.xquat[4 * h + 3], data.xquat[4 * h])).elements;
  // column-major: R[0..2] is the head's x axis in the world, etc.
  const toLocal = (v) => [R[0] * v[0] + R[1] * v[1] + R[2] * v[2], R[4] * v[0] + R[5] * v[1] + R[6] * v[2], R[8] * v[0] + R[9] * v[1] + R[10] * v[2]];
  const cr = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  // the head's free joint: linear velocity/acceleration in the world, angular in the head's frame
  const acc = M.sum.map((x) => x / M.n);
  M.sum.fill(0); M.n = 0;
  const lp = 1 - Math.exp(-dt / 0.012);
  M.acc = M.acc ? M.acc.map((x, k) => x + (acc[k] - x) * lp) : acc;
  const w = [data.qvel[headDof + 3], data.qvel[headDof + 4], data.qvel[headDof + 5]];
  const al = M.acc.slice(3, 6);
  const rO = [SCREEN.centre[0] / 1000, 0, (SCREEN.centre[2] - built.zHome) / 1000];
  const aOrigin = toLocal(M.acc.slice(0, 3));
  const e = cr(al, rO), c = cr(w, cr(w, rO));
  const aO = [aOrigin[0] + e[0] + c[0], aOrigin[1] + e[1] + c[1], aOrigin[2] + e[2] + c[2]];
  screen.face.update(dt, { g: toLocal([0, 0, -9.81]), aO, w, al, right: SCREEN.right, up: SCREEN.up }, GU0);
  if (display === "lcd") { lcd.update(dt, screen.face); lcd.draw(); } else screen.draw();
}

// ---------- physics ----------
let mujoco, model, data, built, robotGroup, bodies = [], jq = [], jv = [], headId = -1, baseId = -1, headDof = 0;
let collider = null, collisionData = null, lastHits = "", homeInv = {};
const COLLISION_URL = "models/collision.json";
settings.collide = true;
$("#collide").addEventListener("change", (e) => { settings.collide = e.target.checked; });
$("#shapes").addEventListener("change", () => { if (shapeGroup) shapeGroup.forEach((o) => { o.visible = $("#shapes").checked; }); });
// every body's home pose (scene mm), inverted: what takes a base-frame part onto its body
function computeHomes() {
  homeInv = {};
  for (const g of bodies) {
    const id = g.userData.id;
    homeInv[g.userData.body] = new THREE.Matrix4().compose(
      new THREE.Vector3(data.xpos[3 * id] * 1000, data.xpos[3 * id + 1] * 1000, data.xpos[3 * id + 2] * 1000),
      new THREE.Quaternion(data.xquat[4 * id + 1], data.xquat[4 * id + 2], data.xquat[4 * id + 3], data.xquat[4 * id]),
      new THREE.Vector3(1, 1, 1)).invert();
  }
}
// the collision shapes, drawn on their bodies (Settings → Show collision shapes)
let shapeGroup = null;
function buildShapeView() {
  if (!collisionData || !bodies.length || !THREE.ConvexGeometry) return;
  const byBody = {};
  for (const g of bodies) byBody[g.userData.body] = g;
  const mat = new THREE.MeshBasicMaterial({ color: 0xa12767, transparent: true, opacity: 0.22, depthWrite: false });
  const edge = new THREE.LineBasicMaterial({ color: 0xa12767, transparent: true, opacity: 0.7 });
  const show = $("#shapes").checked;
  shapeGroup = [];
  const lift = new THREE.Matrix4().makeTranslation(0, 0, built.baseZ);
  for (const p of collisionData.pieces) {
    const g = byBody[p.body]; if (!g) continue;
    const M = homeInv[p.body].clone().multiply(lift);
    const geo3 = new THREE.ConvexGeometry(p.points.map((q) => new THREE.Vector3(...q).applyMatrix4(M)));
    const mesh = new THREE.Mesh(geo3, mat);
    mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo3, 20), edge));
    mesh.visible = show; mesh.userData.shape = true;
    g.add(mesh); shapeGroup.push(mesh);
  }
  const rd = collisionData.rod;
  for (let i = 0; i < 6; i++) {
    const g = byBody["rod" + i]; if (!g) continue;
    const z0 = rd.start + 4, z1 = rd.length - rd.end - 4;
    const cyl = new THREE.CylinderGeometry(rd.radius, rd.radius, z1 - z0, 16, 1, true);
    cyl.rotateX(Math.PI / 2); cyl.translate(0, 0, (z0 + z1) / 2);
    const mesh = new THREE.Mesh(cyl, mat);
    mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(cyl, 20), edge));
    mesh.visible = show; mesh.userData.shape = true;
    g.add(mesh); shapeGroup.push(mesh);
  }
}
const geo = makeGeometry(SKELETON);
const servos = Array.from({ length: 6 }, () => new Servo(STS3215));
let ikOk = true, lastGoals = [0, 0, 0, 0, 0, 0], busClock = 0, cmdPose = null;

function rebuild() {
  if (!mujoco) return;
  // the motors, arms, rods and boots weigh 462 g; the rest is the printed base with its electronics, and the head
  const headMass = settings.mass / 1000, baseMass = Math.max(0.03, settings.weight / 1000 - 0.462 - headMass);
  built = buildModel(geo, { headMass, baseMass, armature: VERSIONS[version].armature, friction: VERSIONS[version].friction, contacts: collisionData && collisionData.contacts, pinned: $("#pin").checked });
  if (data && data.delete) data.delete();
  if (model && model.delete) model.delete();
  model = mujoco.MjModel.from_xml_string(built.xml);
  data = new mujoco.MjData(model);
  jq = built.joints.map((n) => model.jnt_qposadr[mujoco.mj_name2id(model, JOINT, n)]);
  jv = built.joints.map((n) => model.jnt_dofadr[mujoco.mj_name2id(model, JOINT, n)]);
  headId = mujoco.mj_name2id(model, BODY, "head");
  headDof = model.jnt_dofadr[mujoco.mj_name2id(model, JOINT, "head_free")];
  if (collisionData) collider = new SelfCollision(geo, built.zHome, collisionData);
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
  computeHomes();
  attachCad();
  buildShapeView();
  // the commanded-pose outline rides on the base
  const baseGroup = bodies.find((g) => g.userData.body === "base");
  if (baseGroup) baseGroup.add(ghost);
}

// ---------- CAD model (Onshape export, see build/build_model.mjs) ----------
// Each part is in the base frame at the home pose (metres). Parent it to its sim body with the
// body's home pose taken out, so it moves with the body from then on.
let cad = null, cadParts = {};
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
  cadParts = {}; lastHits = "";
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
    obj.traverse((o) => { if (o.isMesh) o.material = o.material.clone(); });
    (cadParts[node.name] = cadParts[node.name] || []).push(obj);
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
  lastBase = null;
  if (walker) walker.reset();
  yaws = [];
  if (gaits) { gaits.reset(); gaiting = false; }
  if (uni) { uni.reset(); driving = false; steerYaw = null; }
  jumper = null; updateWalkButton();
  faceMotion.sum.fill(0); faceMotion.n = 0; faceMotion.acc = null;
  screen.face.reset(); lcd.reset();
  screen.face.setLiquid($("#liquid").checked);
  mujoco.mj_resetData(model, data);
  mujoco.mj_forward(model, data);
  servos.forEach((s) => s.reset(0));
  lastGoals = [0, 0, 0, 0, 0, 0];
  busClock = 0; simTime = 0;
}

// the controller: target pose -> IK -> goal positions over the bus
// is this pose safe to send? reach, the servo limit, the ball joints, then self-collision
const absPose = (p) => ({ x: p.x, y: p.y, z: built.zHome + p.z, roll: p.roll, pitch: p.pitch, yaw: p.yaw });
function evaluate(p, all = false) {
  const ap = absPose(p), ik = solveIK(geo, ap);
  if (!ik.ok) return { ok: false, ik, why: "reach" };
  if (!ik.inLimit) return { ok: false, ik, why: "limit" };
  if (!collider || !settings.collide) return { ok: true, ik };
  const c = collider.check(ap, ik, all);
  return { ok: c.ok, ik, why: c.joint ? "joint" : "hit", joint: c.joint, hits: c.hits };
}
function explain(r) {
  if (r.why === "reach") return "Out of reach: the rods can't get there.";
  if (r.why === "limit") return `Past the ±${SKELETON.servoLimit}° servo limit.`;
  if (r.why === "joint") return `S${r.joint.i + 1}'s ball joint at the ${r.joint.end} would bend ${r.joint.angle.toFixed(0)}° (limit ${collider.jointLimit}°).`;
  const [a, b] = r.hits[0];
  return `${PART_LABEL(a)} would hit ${PART_LABEL(b)}.`.replace(/^./, (c) => c.toUpperCase());
}
// the controller: target pose -> checks -> goal positions over the bus. A pose that fails is
// approached as far as it safely can be (a search along the way from the last safe pose).
function busTick() {
  const off = moveOffset();
  if (preview) { for (const k in pose) pose0[k] = preview[k]; } else for (const k in pose) pose0[k] = pose[k];
  const want = {};
  const act = player && player.running ? player.offset : null;     // a scene holds the head too
  for (const k in pose) want[k] = pose0[k] + (off[k] || 0) + (act ? act[k] : 0);
  // walking: the head pose (sliders + moves) is an offset on the walker's pose
  if (walking || gaiting || driving || jumper) { walkOffset = want; return; }
  // walk the straight path from the last safe pose in steps of at most 1.5 mm / 1.5°, so a big
  // jump can't pass through a collision; stop at the first failure (refined by bisection)
  const from = cmdPose || { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 };
  const lerp = (t) => { const q = {}; for (const k in want) q[k] = from[k] + (want[k] - from[k]) * t; return q; };
  const span = Math.max(...Object.keys(want).map((k) => Math.abs(want[k] - from[k])));
  const n = Math.min(60, Math.max(1, Math.ceil(span / 1.5)));
  let r = null, send = null, blocked = null, tOk = 0;
  for (let k = 1; k <= n; k++) {
    const rk = evaluate(lerp(k / n));
    if (!rk.ok) {
      blocked = rk;
      let lo = tOk, hi = k / n;
      for (let it = 0; it < 7; it++) { const mid = (lo + hi) / 2, rm = evaluate(lerp(mid)); if (rm.ok) { lo = mid; r = rm; } else hi = mid; }
      tOk = lo;
      break;
    }
    r = rk; tOk = k / n;
  }
  if (r && tOk > 0) send = lerp(tOk);
  if (blocked && tOk === 0) r = null;
  if (send && r) {
    lastGoals = r.ik.angles.map((a, i) => (a - built.homeAngles[i]) * D2R);
    lastGoals.forEach((g, i) => servos[i].command(g));
    cmdPose = send;
  }
  ikOk = !blocked;
  if (blocked) {
    if (blocked.why === "hit") {
      // name every part touching just past the stopping point, for the highlight
      const full = evaluate(lerp(Math.min(1, tOk + 1.5 / Math.max(span, 1e-6))), true);
      if (!full.ok && full.hits && full.hits.length) blocked.hits = full.hits;
    }
    setIk(false, explain(blocked) + " Stopped short.");
    highlight(blocked.hits || [], blocked.joint);
  } else { setIk(true, collider && settings.collide ? "Clear: no parts touching" : "IK ok"); highlight([], null); }
}
// tint the parts that would collide
function highlight(hits, joint) {
  const names = new Set();
  for (const [a, b] of hits) for (const n of [a, b]) names.add(n);
  if (joint) names.add(`rod-${joint.i}`);
  const key = [...names].sort().join();
  if (key === lastHits) return;
  lastHits = key;
  const expand = (n) => n.startsWith("arm-") ? [n, n.replace("arm", "boot"), n.replace("arm", "armjoint")] : [n];
  const lit = new Set([...names].flatMap(expand));
  for (const [n, objs] of Object.entries(cadParts)) for (const o of objs) o.traverse((m) => {
    if (m.isMesh && m.material.emissive) m.material.emissive.setHex(lit.has(n) ? 0xb0103a : 0x000000);
  });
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
  for (let k = 0; k < 6; k++) faceMotion.sum[k] += data.qacc[headDof + k];
  faceMotion.n++;
  simTime += dt;
  if (player) player.tick(dt);
  if (clip) { walkClock -= dt; if (walkClock <= 0) { clipTick(); walkClock += 0.005; } return; }     // an animation has the motors to itself
  if (jumper) {
    walkClock -= dt;
    if (walkClock <= 0) { jumpTick(); walkClock += 0.005; }
  } else if (driving) {
    walkClock -= dt;
    if (walkClock <= 0) { driveTick(); walkClock += uni.dt; }
  } else if (walking) {
    walkClock -= dt;
    if (walkClock <= 0) { walkTick(); walkClock += walker.dt; }
  } else if (gaiting) {
    walkClock -= dt;
    if (walkClock <= 0) { gaitTick(); walkClock += gaits.dt; }
  }
  busClock -= dt;
  if (busClock <= 0) { busTick(); busClock += 1 / settings.rate; }
}

// ---------- walking: Stewy V2's walker A, its IK, V3's servos ----------
let walker = null, walking = false, walkClock = 0, walkOffset = null;
const WALK_DIRS = [];   // filled once the directions are measured: [{k, mirror, label}]
function walkTick() {
  const lim = SKELETON.servoLimit * D2R;
  const goals = walker.step(walkOffset).map((g) => Math.max(-lim, Math.min(lim, g)));
  goals.forEach((g, i) => servos[i].command(g - built.homeAngles[i] * D2R));
  lastGoals = goals;
}
function setWalking(on, dir = null) {
  if (!walker || (on && clip)) return;
  walking = on;
  updateWalkButton();
  if (on) {
    stopMove();
    walker.reset();
    const d = dir || $("#walk-dir").value.split(",");
    walker.k = +d[0]; walker.mirror = d[1] === "1";
    walkClock = 0;
    walkOffset = null;
    setIk(true, "Walking: Stewy V2's walker A through V2's IK. The head pose and moves add to its pose; collision checks are paused.");
  } else { cmdPose = null; setIk(true, "Stopped walking"); }
}
function startWalk() {
  const v = $("#walk-dir").value;
  endDrive();
  if (GAIT_DIRS[v]) { if (walking) setWalking(false); setGait(...GAIT_DIRS[v]); }
  else { if (gaiting) { gaits.reset(); gaiting = false; } if (walking) setWalking(false); setWalking(true); }
  updateWalkButton();
}
$("#walk").addEventListener("click", () => {
  if (player && player.running) player.stop();
  if (walking) setWalking(false); else if (gaiting && gaits.want) { setGait(null); updateWalkButton(); } else startWalk();
});
$("#walk-dir").addEventListener("change", () => { if (walking || gaiting) startWalk(); });

// ---------- V3's own gaits, and driving to a place ----------
let gaits = null, gaiting = false;
const GAIT_DIRS = { fwd: ["forward", 0, false], back: ["back", 0, false], fl: ["forward", 1, false], fr: ["forward", 2, false],
  bl: ["back", 2, false], br: ["back", 1, false], tl: ["turn", 0, false], tr: ["turn", 0, true] };
function setGait(name, k = 0, mirror = false) {
  if (!gaits || clip) return;
  if (name && !gaiting) { endDrive(); if (walking) setWalking(false); stopMove(); gaiting = true; walkClock = 0; walkOffset = null; setIk(true, "Playing one of the earlier, separate gaits."); }
  gaits.set(name, k, mirror);
}
function gaitTick() {
  lastGoals = gaits.step(walkOffset).map((g, i) => (g - built.homeAngles[i]) * D2R);
  lastGoals.forEach((g, i) => servos[i].command(g));
  if (!gaits.active) { gaiting = false; cmdPose = walkOffset ? { ...walkOffset } : null; updateWalkButton(); }
}
function updateWalkButton() {
  const on = walking || (gaiting && !!gaits.want);
  $("#walk").classList.toggle("on", on); $("#walk").textContent = on ? "Stop" : "Play old gait";
}
// ---------- the one walk: steer with (forward, left, turn), in any mix ----------
let uni = null, driving = false, jumper = null, jumpPlan = null, steerYaw = null, offNow = { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 };
const homeIk = () => solveIK(geo, absPose({ x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 })).angles;
// how far the held head pose moves each servo; the walk is added on top
function headServo(o) {
  for (let s = 1; s > 0.05; s *= 0.7) {
    const r = solveIK(geo, absPose({ x: o.x * s, y: o.y * s, z: o.z * s, roll: o.roll * s, pitch: o.pitch * s, yaw: o.yaw * s }));
    if (r.ok && r.inLimit) { const h = homeIk(); return r.angles.map((v, i) => (v - h[i]) * D2R); }
  }
  return [0, 0, 0, 0, 0, 0];
}
function endDrive() { if (driving) { driving = false; uni.reset(); steerYaw = null; } }
let sent = [0, 0, 0], steerNow = [0, 0, 0], off = [], lean = 0, ask = 0;
function steer(f, l, t) {
  if (!uni || clip) return;
  steerNow = [f, l, t];
  if (!driving) {
    if (!f && !l && !t) return;
    if (jumper) return;
    if (walking) setWalking(false);
    if (gaiting) { gaits.reset(); gaiting = false; }
    offNow = cmdPose ? { ...cmdPose } : { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 };
    stopMove(); uni.reset(); yaws = []; driving = true; walkClock = 0; walkOffset = null; steerYaw = null;
    setIk(true, "Walking: one pattern for every direction. A held head pose is added at up to half strength.");
    updateWalkButton();
  }
  uni.steer(f, l, t); sent = [f, l, t];
}
function driveTick() {
  noteYaw(); if (yaws.length > 1200) yaws.splice(0, 600);
  // hold the heading with the IMU: keep a target heading that turns at the rate the stick asks for, and
  // lean the steering by how far off he is, averaged over one stride so his sway doesn't count
  if ($("#hold").checked && uni.effort > 0.05 && (steerNow[0] || steerNow[1])) {
    const y = yaws[yaws.length - 1], m = Math.max(1, Math.hypot(...steerNow));
    if (steerYaw === null) { steerYaw = y; off = []; lean = 0; }
    ask += (steerNow[2] / m - ask) * uni.dt / 0.18;
    steerYaw += ask * uni.p.speed.turn * D2R * uni.dt;
    if (steerNow[2] && Math.abs(steerYaw - y) > 0.6) steerYaw = y + 0.6 * Math.sign(steerYaw - y);
    off.push(steerYaw - y); if (off.length > 600) off.splice(0, 300);
    const w = off.slice(-Math.round(uni.stride / uni.dt)), e = w.reduce((s, b) => s + b, 0) / w.length;
    lean = Math.max(-0.35, Math.min(0.35, lean + 0.5 * e * uni.dt));
    sent = [steerNow[0], steerNow[1], steerNow[2] + Math.max(-0.5, Math.min(0.5, 1.1 * e + lean))]; uni.steer(...sent);
  } else { steerYaw = null; ask = 0; uni.steer(...steerNow); }
  // ease the held head pose in and out, so a look never jolts the legs
  const want = walkOffset || offNow, k = 1 - Math.exp(-uni.dt / 0.15), amt = 1 - 0.5 * Math.min(1, uni.effort * 2);
  for (const n in offNow) offNow[n] += ((want[n] || 0) * amt - offNow[n]) * k;
  const g = uni.step(), h = headServo(offNow), lim = SKELETON.servoLimit * D2R;
  lastGoals = g.map((v, i) => Math.max(-lim, Math.min(lim, v + h[i])));
  lastGoals.forEach((v, i) => servos[i].command(v));
  if (uni.still && steerNow.every((v) => !v)) { driving = false; cmdPose = { ...offNow }; updateWalkButton(); setIk(true, "Standing"); }
}
function jump() {
  if (jumper || !jumpPlan) return;
  if (clip || (player && player.running)) return;
  stopMove(); centre(); if (walking) setWalking(false); if (gaiting) { gaits.reset(); gaiting = false; } endDrive(); steerNow = [0, 0, 0];
  jumper = new Jumper(jumpPlan[version], lastGoals); walkClock = 0; jumpLog = { base: 0, best: 0, air: 0, now: 0 };
}
let jumpLog = null;
function jumpTick() {
  const g = jumper.step(0.005);
  lastGoals = g; g.forEach((v, i) => servos[i].command(v));
  // airborne when nothing touches the floor
  if (jumper.t > jumper.p.wind + jumper.p.hold) {
    if (data.ncon === 0) { jumpLog.now += 0.005; jumpLog.air = Math.max(jumpLog.air, jumpLog.now); } else jumpLog.now = 0;
  }
  if (jumper.done) {
    const ms = jumpLog.air * 1000;
    $("#jump-note").textContent = ms < 20 ? "He didn't leave the floor." : `In the air for ${ms.toFixed(0)} ms, which is a ${(9.81 * jumpLog.air ** 2 / 8 * 1000).toFixed(0)} mm jump.`;
    jumper = null; cmdPose = { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 };
  }
}
// heading, averaged over one stride so the sway of walking doesn't count
let yaws = [];
function noteYaw() {
  const y = basePlace().yaw, last = yaws.length ? yaws[yaws.length - 1] : y;
  yaws.push(last + Math.atan2(Math.sin(y - last), Math.cos(y - last)));
}
function heading() {
  if (!driving || yaws.length < 20) return basePlace().yaw;
  const w = yaws.slice(-Math.round(uni.stride / uni.dt));       // one stride: its average is half a stride behind
  return w.reduce((s, b) => s + b, 0) / w.length + (w[w.length - 1] - w[0]) / 2;
}
const turnGap = (angle) => { const d = angle - heading() - Math.PI; return Math.atan2(Math.sin(d), Math.cos(d)) / D2R; };
// Go toward a direction in the world (rad), curving round to face it on the way. null stops.
const clamp1 = (v) => Math.max(-1, Math.min(1, v));
function drive(angle) {
  if (angle === null) { if (driving) steer(0, 0, 0); return; }
  const e = turnGap(angle), a = Math.abs(e);
  steer(Math.max(0, Math.cos(Math.min(90, a * 1.4) * D2R)), 0, clamp1(e / 35));
}
function face(angle) {                    // turn in place toward a direction; true once there and still
  const e = turnGap(angle);
  if (Math.abs(e) < 7 || (!driving && Math.abs(e) < 10)) { if (!driving) return true; steer(0, 0, 0); return false; }
  steer(0, 0, clamp1(Math.sign(e) * Math.max(0.5, Math.abs(e) / 35)));
  return false;
}
function basePlace() {
  const b = 3 * baseId, q = 4 * baseId, [w, x, y, z] = data.xquat.slice(q, q + 4);
  return { x: data.xpos[b] * 1000, y: data.xpos[b + 1] * 1000, yaw: Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) };
}
// move and turn (deg) the standing robot, after a reset
function placeRobot(x, y, yaw = 0) {
  for (const n of ["base_free", "head_free"]) {        // both sit on the z axis at home
    const a = model.jnt_qposadr[mujoco.mj_name2id(model, JOINT, n)];
    data.qpos[a] += x / 1000; data.qpos[a + 1] += y / 1000;
    data.qpos[a + 3] = Math.cos(yaw * D2R / 2); data.qpos[a + 6] = Math.sin(yaw * D2R / 2);
  }
  mujoco.mj_forward(model, data);
  lastBase = null;
}

// ---------- voice: speaker and mic ----------
const speaker = new Speaker(), mic = new Mic();
$("#vol").addEventListener("input", (e) => { speaker.setVolume(+e.target.value / 100); $("#vol-o").textContent = `${e.target.value}%`; });
$("#small-speaker").addEventListener("change", (e) => { speaker.small = e.target.checked; });
$("#mic").addEventListener("click", async () => {
  if (mic.on) mic.stop();
  else {
    try { await mic.start(); $("#mic-note").textContent = MIC_NOTE; }
    catch (e) { $("#mic-note").textContent = "The microphone is blocked. Allow it in your browser's site settings, then try again. Scenes still run without it."; }
  }
  $("#mic").classList.toggle("on", mic.on);
  $("#mic").textContent = mic.on ? "Turn mic off" : "Turn mic on";
});
const MIC_NOTE = $("#mic-note").textContent;
let micTime = performance.now();
function updateVoice() {
  const now = performance.now(), dt = Math.min(0.1, (now - micTime) / 1000);
  micTime = now;
  const lvl = mic.read(), said = speaker.level(simTime);
  if (player && player.listening && mic.on && mic.detector.update(lvl, dt)) player.answer();
  $("#spk-level").style.width = `${said * 100}%`;
  $("#mic-level").style.width = `${Math.min(100, lvl * 700)}%`;
  $("#mic-state").textContent = !mic.on ? "off" : !(player && player.listening) ? "on" : mic.detector.talking ? "hearing you" : "listening";
}

// ---------- scenes ----------
let player = null, set = null, keepFollow = true;
const VIEWS = { desk: [[-430, -400, 205], [85, -250, 95]], jd: [[-620, 30, 420], [60, -170, 60]] };
function setView(name) { const [p, t] = VIEWS[name]; camera.position.set(...p); controls.target.set(...t); }
async function loadScene(url) {
  const r = await fetch(url);
  if (!r.ok) throw new Error(`${url}: HTTP ${r.status}`);
  const sc = await r.json();
  await speaker.load(Object.fromEntries(Object.entries(sc.lines).filter(([, l]) => l.file).map(([k, l]) => [k, l.file])));
  player = new ScenePlayer(sc, { base: basePlace, headHeight: 160, drive, face, speaker, mic, screen: screen.face, now: () => simTime, rate: () => settings.slow });
  set = buildSet(sc); set.visible = false; scene.add(set);
  $("#scene-title").textContent = sc.title;
  $("#steps").innerHTML = "";
  sc.steps.forEach((s) => {
    const li = document.createElement("li"), line = sc.lines[s.say || s.hear], said = line ? line.text + (s.say && !line.file ? " (no sound yet)" : "") : "";
    li.textContent = s.name;
    if (said) { const q = document.createElement("q"); q.textContent = said; li.appendChild(q); }
    $("#steps").appendChild(li);
  });
  player.onChange = () => {
    [...$("#steps").children].forEach((li, i) => { li.classList.toggle("on", i === player.index); });
    $("#play").textContent = player.running ? "Stop" : "Play scene"; $("#play").classList.toggle("on", player.running);
    $("#answer").disabled = !player.listening;
    if (!player.running) $("#follow").checked = keepFollow;
  };
  $("#play").disabled = false;
}
function playScene() {
  if (player.running) { player.stop(); return; }
  stopClip(); preview = null; speaker.wake(); stopMove(); centre(); setWalking(false); padSet(0, 0);
  $("#pin").checked && ($("#pin").checked = false, rebuild());
  reset(); placeRobot(...player.scene.start);
  keepFollow = $("#follow").checked; $("#follow").checked = false;
  $("#ghost").checked = false; $("#set").checked = true; showSet();
  setView("desk");
  player.start();
}
function showSet() { const on = $("#set").checked; if (set) set.visible = on; grid.visible = !on; }
$("#set").addEventListener("change", showSet);
$("#play").addEventListener("click", playScene);
$("#answer").addEventListener("click", () => player.answer());
$("#view-desk").addEventListener("click", () => setView("desk"));
$("#view-jd").addEventListener("click", () => setView("jd"));

// ---------- playing a built animation: exactly the motor targets the robot would get ----------
let clip = null, preview = null, builder = null; const pose0 = { ...pose };
function halt() {                         // everything that moves him, off
  if (player && player.running) player.stop();
  if (tour) { tour = null; $("#show-off").textContent = "Show me a tour"; }
  stopMove(); centre(); if (walking) setWalking(false); if (gaiting) { gaits.reset(); gaiting = false; updateWalkButton(); }
  padSet(0, 0); endDrive(); steerNow = [0, 0, 0]; jumper = null; speaker.stop(); screen.face.setMood("neutral"); screen.face.setGaze(null); screen.face.voice = 0;
}
function playClip(b, o) {
  speaker.wake(); stopClip(); halt(); preview = null;
  if ($("#pin").checked) { $("#pin").checked = false; rebuild(); }
  reset(); placeRobot(...(o.start || [0, 0, 0])); $("#set").checked = !!o.desk; showSet(); if (o.desk) { $("#follow").checked = false; setView("desk"); }
  clip = { b, o, i: Math.min(b.n - 1, Math.round((o.from || 0) / 0.005)), e: 0, held: 0 }; walkClock = 0;
  while (clip.e < b.events.length && b.events[clip.e].t < clip.i * 0.005 - 1e-6) { const v = b.events[clip.e++]; if (v.mood) look(v); }
  setIk(true, "Playing an animation: the same motor targets the robot would get.");
}
function look(v) { screen.face.setMood(v ? v.mood : "neutral"); screen.face.setGaze(v && (v.gx || v.gy) ? { x: v.gx, y: v.gy } : null); }
function stopClip() { if (!clip) return; const o = clip.o; clip = null; cmdPose = { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 }; speaker.stop(); screen.face.voice = 0; look(null); setIk(true, "Standing"); if (o.onEnd) o.onEnd(); }
function clipTick() {
  const c = clip, t = c.i * 0.005; screen.face.voice = speaker.level(simTime);
  if (c.held) { if (c.held !== true && simTime > c.held) c.held = 0; else return; }
  while (c.e < c.b.events.length && c.b.events[c.e].t <= t + 1e-6) {
    const v = c.b.events[c.e++];
    if (v.mood) look(v);
    else if (v.say) speaker.say(v.say, simTime, settings.slow);
    else if (v.wait) { c.held = c.o.waits ? true : simTime + 1.5; if (c.o.waits) c.o.onWait(); return; }
  }
  if (c.i >= c.b.n) { stopClip(); return; }
  lastGoals = Array.from(c.b.frames.subarray(c.i * 6, c.i * 6 + 6), (v) => v * D2R); lastGoals.forEach((v, i) => servos[i].command(v));
  if (c.i % 10 === 0) c.o.onTick(t);
  c.i++;
}
const walks = {};
function setWalkStyle(n) { halt(); uni = new UnifiedWalker(walks[n]); $("#style").value = n; }
$("#style").addEventListener("change", (e) => { stopClip(); setWalkStyle(e.target.value); });

// ---------- keys ----------
const held = new Set();
addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT" && e.target.type !== "checkbox" && e.target.type !== "range") return;
  const k = e.key.toLowerCase();
  if (k === "c") centre();
  else if (k === "r") { stopClip(); if (player && player.running) player.stop(); reset(); }
  else if (k === "enter" && player && player.listening && e.target.tagName !== "BUTTON") player.answer();
  else if (k === "j") jump();
  else if (["arrowleft", "arrowright", "arrowup", "arrowdown", "q", "e", "w", "a", "s", "d", "shift"].includes(k)) { held.add(k); e.preventDefault(); }
});
addEventListener("keyup", (e) => held.delete(e.key.toLowerCase()));
addEventListener("blur", () => held.clear());
function applyKeys(dt) {
  const r = 40 * dt, m = 40 * dt; // deg/s, mm/s
  if (held.has("arrowleft")) setPose("yaw", pose.yaw + r);
  if (held.has("arrowright")) setPose("yaw", pose.yaw - r);
  if (held.has("arrowup")) setPose("pitch", pose.pitch - r);
  if (held.has("arrowdown")) setPose("pitch", pose.pitch + r);
  // W A S D walk, Q E turn, Shift slow
  const key = (p, n) => (held.has(p) ? 1 : 0) - (held.has(n) ? 1 : 0), slow = held.has("shift") ? 0.5 : 1;
  const f = key("w", "s") * slow, l = key("a", "d") * slow, t = key("q", "e") * slow, any = f || l || t;
  if (clip || (player && player.running)) { keyDrive = false; return; }
  if (any) { keyDrive = true; steer(f, l, t); drawPad(f, l); }
  else if (keyDrive) { keyDrive = false; steer(pad.f, pad.l, pad.t); drawPad(pad.f, pad.l); }
}
let keyDrive = false;

// ---------- steering pad ----------
const pad = { f: 0, l: 0, t: 0 }, padEl = $("#pad"), knob = $("#knob"), turnEl = $("#turn");
function drawPad(f, l) { const n = Math.max(1, Math.hypot(f, l)); knob.style.transform = `translate(${(-l / n) * 46}px, ${(-f / n) * 46}px)`; }
function padSet(f, l, t = 0) { pad.f = f; pad.l = l; pad.t = t; turnEl.value = -t * 100; drawPad(f, l); if (!(player && player.running)) steer(f, l, t); }
function padMove(e) {
  const r = padEl.getBoundingClientRect(); let x = (e.clientX - r.left - r.width / 2) / 46, y = (e.clientY - r.top - r.height / 2) / 46;
  const n = Math.hypot(x, y); if (n > 1) { x /= n; y /= n; } if (n < 0.12) x = y = 0;
  padSet(-y, -x, pad.t);
}
padEl.addEventListener("pointerdown", (e) => { if (player && player.running) player.stop(); padEl.setPointerCapture(e.pointerId); padMove(e); });
padEl.addEventListener("pointermove", (e) => { if (padEl.hasPointerCapture(e.pointerId)) padMove(e); });
for (const n of ["pointerup", "pointercancel"]) padEl.addEventListener(n, () => padSet(0, 0, pad.t));
turnEl.addEventListener("input", () => { if (player && player.running) player.stop(); padSet(pad.f, pad.l, Math.abs(turnEl.value) < 8 ? 0 : -turnEl.value / 100); });
for (const n of ["pointerup", "pointercancel", "change"]) turnEl.addEventListener(n, () => padSet(pad.f, pad.l, 0));
$("#jump").addEventListener("click", jump);
$("#show-off").addEventListener("click", () => { if (tour) { tour = null; steer(0, 0, 0); } else { if (player && player.running) player.stop(); tour = { t0: simTime }; } });
// a walk that uses everything, to see the joins
const TOUR = [[2.2, 1, 0, 0], [2, 0.75, 0, 0.6], [1.8, 0, 0, 1], [1.8, 0, 1, 0], [1.8, 0.7, -0.7, 0], [1.6, -1, 0, 0], [1.6, 0, 0, -1], [1.2, 0, 0, 0], [1.8, 0.5, 0, 0], [1.5, 0, 0, 0]];
let tour = null;
function tourTick() {
  if (!tour) return;
  let t = simTime - tour.t0; if (t < 0) { tour = null; return; }
  for (const [T, f, l, w] of TOUR) { if (t < T) { steer(f, l, w); drawPad(f, l); turnEl.value = -w * 100; $("#show-off").textContent = "Stop tour"; return; } t -= T; }
  tour = null; padSet(0, 0, 0); $("#show-off").textContent = "Show me a tour";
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
  ghost.visible = $("#ghost").checked && !!cmdPose && !walking && !gaiting && !driving && !jumper;
  if (cmdPose) {
    ghost.position.set(cmdPose.x, cmdPose.y, built.zHome + cmdPose.z);   // in the base's frame
    ghost.rotation.set(cmdPose.roll * D2R, cmdPose.pitch * D2R, cmdPose.yaw * D2R, "ZYX");
  }
}
let uiClock = 0;
function updateUi() {
  if (display === "lcd") $("#lcd-stat").textContent = `${lcd.sent.length} updates a second · last one ${lcd.bytes} bytes, ${(lcd.bytes * 0.36).toFixed(0)} ms`;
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
    // the head's pose in the base's frame (the base can move now)
    const h = headId, b = 3 * h, bb = 3 * baseId;
    const qb = new THREE.Quaternion(data.xquat[4 * baseId + 1], data.xquat[4 * baseId + 2], data.xquat[4 * baseId + 3], data.xquat[4 * baseId]);
    const qbi = qb.clone().invert();
    const want = new THREE.Vector3(cmdPose.x, cmdPose.y, built.zHome + cmdPose.z);
    const got = new THREE.Vector3((data.xpos[b] - data.xpos[bb]) * 1000, (data.xpos[b + 1] - data.xpos[bb + 1]) * 1000, (data.xpos[b + 2] - data.xpos[bb + 2]) * 1000).applyQuaternion(qbi);
    const qw = new THREE.Quaternion().setFromEuler(new THREE.Euler(cmdPose.roll * D2R, cmdPose.pitch * D2R, cmdPose.yaw * D2R, "ZYX"));
    const qg = qbi.clone().multiply(new THREE.Quaternion(data.xquat[4 * h + 1], data.xquat[4 * h + 2], data.xquat[4 * h + 3], data.xquat[4 * h]));
    $("#hud").textContent = `t ${simTime.toFixed(1)} s · head error ${want.distanceTo(got).toFixed(1)} mm, ${(qw.angleTo(qg) / D2R).toFixed(1)}°`;
  }
}

// the camera keeps its view of Stewy as it walks (moves with the base, in the floor plane)
let lastBase = null;
function followBase() {
  const b = 3 * baseId, x = data.xpos[b] * 1000, y = data.xpos[b + 1] * 1000;
  if (lastBase && $("#follow").checked) {
    const dx = x - lastBase[0], dy = y - lastBase[1];
    camera.position.x += dx; camera.position.y += dy; controls.target.x += dx; controls.target.y += dy;
  }
  lastBase = [x, y];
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
  tourTick();
  updateVoice();
  advance(dt);
  if (builder) builder.tick();
  requestAnimationFrame(frame);
}
// one drawn frame, dt real seconds after the last
function advance(dt) {
  const steps = Math.round((dt * settings.slow) / model.opt.timestep);
  for (let k = 0; k < steps; k++) physicsStep();
  if (steps > 0) updateFace(steps * model.opt.timestep);
  draw();
  uiClock -= dt;
  if (uiClock <= 0) { updateUi(); uiClock = 0.1; }
  followBase();
  controls.update();
  renderer.render(scene, camera);
}

async function fetchWasm() {
  const r = await fetch("vendor/mujoco.wasm.gz");
  if (!r.ok) throw new Error(`vendor/mujoco.wasm.gz: HTTP ${r.status}`);
  return new Response(r.body.pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
}

let animBot = null, animBuilt = null;      // rebuilt when the model is
function robotFor() { if (animBuilt !== built) { animBuilt = built; animBot = animRobot({ geo, built, collider, walks }); } return animBot; }
async function main() {
  if (!window.THREE) throw new Error("three.js did not load (the CDN was blocked or offline).");
  if (matchMedia("(min-width: 761px)").matches) $("#settings").open = true;
  say("Loading the physics engine…");
  const wasmBinary = await fetchWasm();
  mujoco = await loadMujoco({ wasmBinary });
  try { collisionData = await (await fetch(COLLISION_URL)).json(); } catch (e) { console.warn("no collision shapes; self-collision checks are off", e); }
  try {
    walker = new V2Walker(await (await fetch("policies/v2_walk_a.json")).json());
    console.log("V2 walker A loaded; network matches the PyTorch test vector to", walker.testError.toExponential(1));
  } catch (e) { console.warn("walker failed to load", e); $("#walk").disabled = true; }
  // the page draws nothing until these are in
  const gaitJson = await (await fetch("policies/v3_gaits.json")).json();
  rebuild();
  gaits = new GaitWalker(gaitJson, geo, built.zHome);
  walks.current = await (await fetch("policies/v3_walk.json")).json(); walks.smooth = await (await fetch("policies/v3_walk_smooth.json")).json(); walks.fast = await (await fetch("policies/v3_walk_fast.json")).json();
  uni = new UnifiedWalker(walks.current);
  jumpPlan = await (await fetch("policies/v3_jump.json")).json();
  say("Loading the model…");
  try { await loadCad(); attachCad(); } catch (e) { console.warn("CAD model failed to load; showing simple shapes", e); }
  try { await loadScene("scenes/video1.json"); } catch (e) { console.warn("scene failed to load", e); $("#scene-title").textContent = "The scene didn't load."; }
  builder = makeBuilder({
    robot: { walks, angles: (p) => robotFor().angles(p), clear: (p) => robotFor().clear(p) },
    lines: () => Object.fromEntries(Object.entries(player ? player.scene.lines : {}).filter(([, l]) => l.file).map(([k, l]) => [k, { text: l.text, dur: speaker.lines[k] ? speaker.lines[k].dur : 0 }])),
    play: playClip, stop: stopClip, go: () => { if (clip) clip.held = 0; }, preview: (p) => { preview = p; if (p && driving) endDrive(); }, look,
    time: () => simTime, input: () => ({ steer: driving ? sent.slice() : [0, 0, 0], pose: { ...pose } }), resize,
    touch: (a) => { stopClip(); halt(); preview = null; if (uni.p !== walks[a.walk]) setWalkStyle(a.walk); },
  });
  $("#build").disabled = false;
  overlay.hidden = true;
  resize();
  // ?film: the page waits to be stepped with stewy.advance(dt), for rendering a video
  if (!new URLSearchParams(location.search).has("film")) requestAnimationFrame(frame);
  window.stewy = { get builder() { return builder; }, get clip() { return clip; }, setWalkStyle, get sent() { return sent; }, lcd, setDisplay, get display() { return display; }, advance, playScene, setView, basePlace, resize, speaker, mic, get player() { return player; }, get simTime() { return simTime; }, get gaits() { return gaits; }, get uni() { return uni; }, steer, jump, tourTick, get driving() { return driving; }, get jumping() { return !!jumper; }, get steps() { return lastGoals; }, setGait, turnGap, renderer, setWalking, get walker() { return walker; }, camera, controls, face: screen.face, get collider() { return collider; }, get model() { return model; }, get data() { return data; }, mujoco, servos, pose, setPose, startMove, get built() { return built; } };
}
main().catch((e) => { console.error(e); overlay.classList.add("error"); say("Couldn't start: " + e.message); });
