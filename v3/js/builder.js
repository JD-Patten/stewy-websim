// The animation builder: a timeline under the 3D view. Blocks are data for anim.js; this file is only the page part.
import { AXES, MOVES, MOODS, bake, headTrack, length, blockEnd, robotLines } from "./anim.js";
import { STARTERS } from "./starters.js";
import { RobotLink } from "./robotlink.js";

const $ = (s) => document.querySelector(s);
const el = (tag, props = {}, ...kids) => { const e = Object.assign(document.createElement(tag), props); e.append(...kids); return e; };
const LANES = [["walk", "Walk"], ["head", "Head"], ["move", "Moves"], ["face", "Eyes"], ["say", "Voice"], ["wait", "Wait for me"]];
const snap = (t) => Math.max(0, Math.round(t * 20) / 20), copy = (o) => JSON.parse(JSON.stringify(o));
const KEY = "stewy-anim-draft";

// app: { robot, lines(), play(bake, {start, desk, from, waits, onTick, onEnd}), stop(), go(), preview(pose | null), input(), touch() }
export function makeBuilder(app) {
  let a = copy(STARTERS["Say hi"]), sel = null, scale = 60, head = 0, baked = null, playing = false, waiting = false, rec = null, undo = [], redo = [], timer = 0;
  const secs = () => Object.fromEntries(Object.entries(app.lines()).map(([k, l]) => [k, l.dur]));
  try { const d = JSON.parse(localStorage.getItem(KEY)); if (d && d.format === "stewy-anim") a = d; } catch (e) { /* no draft */ }

  // ---------- changes ----------
  const save = () => { try { localStorage.setItem(KEY, JSON.stringify(a)); } catch (e) { /* private window */ } };
  function mark() { undo.push(JSON.stringify(a)); if (undo.length > 80) undo.shift(); redo = []; }
  function changed(full = true) { save(); clearTimeout(timer); timer = setTimeout(rebake, 180); drawBlocks(); if (full) inspect(); preview(); }
  function rebake() { baked = bake(a, app.robot, secs()); drawProblems(); drawBlocks(); return baked; }
  function step(from, to) { if (!from.length) return; to.push(JSON.stringify(a)); a = JSON.parse(from.pop()); sel = null; changed(); }
  function load(next) { mark(); halt(); a = next; sel = null; head = 0; fit(); changed(); }
  const block = () => a.blocks.find((b) => b.id === sel);
  function add(b) {
    mark(); b.id = a.blocks.reduce((m, q) => Math.max(m, q.id), 0) + 1; b.t = snap(head);
    a.blocks.push(b); sel = b.id; head = Math.max(head, b.t + (b.lane === "head" ? b.dur : 0)); changed();
  }
  const ADD = {
    walk: () => add({ lane: "walk", dur: 2, f: 0.8, l: 0, turn: 0 }),
    head: () => { const p = headTrack(a)(head); add({ lane: "head", dur: 0.5, pose: Object.fromEntries(AXES.map((n, i) => [n, Math.round(p[i])])) }); },
    move: () => add({ lane: "move", dur: MOVES.Nod.dur, name: "Nod", size: 1 }),
    face: () => add({ lane: "face", dur: 2, mood: "happy", gx: 0, gy: 0 }),
    say: () => add({ lane: "say", line: Object.keys(app.lines())[0] }),
    wait: () => add({ lane: "wait" }),
  };

  // ---------- timeline ----------
  const lanes = $("#lanes"), ruler = $("#ruler"), ph = $("#playhead"), scroll = $("#tl");
  LANES.forEach(([id, name]) => {
    const label = el("button", { className: "lanename", title: `Add to ${name} at the line` }, name, el("b", {}, "+")); label.onclick = ADD[id]; $("#lanenames").append(label);
    lanes.append(el("div", { className: "lane", id: "lane-" + id }));
  });
  const text = (b) => b.lane === "walk" ? (b.points ? "recorded" : [b.f > 0.05 ? "forward" : b.f < -0.05 ? "back" : "", b.l > 0.05 ? "left" : b.l < -0.05 ? "right" : "", b.turn > 0.05 ? "turn left" : b.turn < -0.05 ? "turn right" : ""].filter(Boolean).join(" + ") || "still")
    : b.lane === "head" ? (b.points ? "recorded" : AXES.some((n) => b.pose[n]) ? "pose" : "centre") : b.lane === "move" ? b.name : b.lane === "face" ? b.mood : b.lane === "say" ? (app.lines()[b.line] || { text: b.line }).text : "wait";
  function drawBlocks() {
    const L = Math.max(length(a, secs()) + 4, scroll.clientWidth / scale), W = L * scale; lanes.style.width = ruler.style.width = W + "px";
    ruler.replaceChildren(...Array.from({ length: Math.ceil(L / (scale < 35 ? 5 : 1)) }, (_, i) => { const s = i * (scale < 35 ? 5 : 1), e = el("span", {}, `${s}s`); e.style.left = s * scale + "px"; return e; }));
    for (const [id] of LANES) $("#lane-" + id).replaceChildren(...a.blocks.filter((b) => b.lane === id).map((b) => {
      const e = el("div", { className: "blk" + (b.id === sel ? " sel" : ""), title: text(b), tabIndex: 0 }, el("span", {}, text(b)));
      e.dataset.id = b.id; e.style.left = b.t * scale + "px"; e.style.width = Math.max(id === "wait" ? 14 : 18, (blockEnd(b, secs()) - b.t) * scale) + "px";
      if (id !== "say" && id !== "wait") e.append(el("i", { className: "grip" }));
      return e;
    }));
    if (baked) for (const p of baked.problems) { const e = el("em", { className: p.bad ? "bad" : "" , title: p.text }); e.style.left = p.t * scale + "px"; ruler.append(e); }
    drawHead();
  }
  function drawHead() { ph.style.left = head * scale + "px"; $("#tl-time").textContent = `${head.toFixed(1)} / ${length(a, secs()).toFixed(1)} s`; }
  function fit() { scale = Math.max(14, Math.min(90, (scroll.clientWidth - 20) / (length(a, secs()) + 1.5))); }
  lanes.addEventListener("pointerdown", (e) => {
    const k = e.target.closest(".blk"); if (!k) { sel = null; seek(e); inspect(); drawBlocks(); return; }
    const id = +k.dataset.id, grip = e.target.classList.contains("grip"); sel = id; const b = block(), t0 = b.t, d0 = b.dur, x0 = e.clientX; let moved = false;
    const move = (m) => {
      const d = (m.clientX - x0) / scale; if (!moved && Math.abs(m.clientX - x0) < 3) return;
      if (!moved) { mark(); moved = true; }
      if (grip) b.dur = Math.max(0.1, snap(d0 + d)); else b.t = snap(t0 + d);
      const at = lanes.querySelector(`[data-id="${id}"]`); if (at) { at.style.left = b.t * scale + "px"; at.style.width = Math.max(14, (blockEnd(b, secs()) - b.t) * scale) + "px"; }
    };
    const up = () => { removeEventListener("pointermove", move); removeEventListener("pointerup", up); removeEventListener("pointercancel", up); if (!moved && b.lane !== "walk") head = b.t + (b.lane === "head" ? b.dur : 0); changed(); };
    addEventListener("pointermove", move); addEventListener("pointerup", up); addEventListener("pointercancel", up); drawBlocks(); inspect();
  });
  const seek = (e) => { halt(); head = Math.max(0, (e.clientX - lanes.getBoundingClientRect().left) / scale); drawHead(); preview(); };
  ruler.addEventListener("pointerdown", (e) => { seek(e); const up = () => { removeEventListener("pointermove", seek); removeEventListener("pointerup", up); }; addEventListener("pointermove", seek); addEventListener("pointerup", up); });
  // stopped: the robot holds the head pose under the line, so a pose can be shaped by eye
  function preview() {
    if (playing || rec || $("#dock").hidden) return;
    const p = headTrack(a)(head); app.preview(Object.fromEntries(AXES.map((n, i) => [n, p[i]])));
    let f = null; for (const b of a.blocks) if (b.lane === "face" && b.t <= head && head <= b.t + b.dur) f = b; app.look(f);
  }

  // ---------- the selected block ----------
  const box = $("#inspect");
  function slider(name, get, set, lo, hi, stepBy, unit) {
    const i = el("input", { type: "range", min: lo, max: hi, step: stepBy, value: get(), ariaLabel: name }), o = el("output", {}, `${(+get()).toFixed(stepBy < 0.1 ? 2 : stepBy < 1 ? 1 : 0)}${unit}`);
    i.addEventListener("pointerdown", mark); i.addEventListener("keydown", mark);
    i.oninput = () => { set(+i.value); o.textContent = `${(+i.value).toFixed(stepBy < 0.1 ? 2 : stepBy < 1 ? 1 : 0)}${unit}`; changed(false); };
    return el("div", { className: "row" }, el("label", {}, name), i, o);
  }
  function pick(name, options, value, set) {
    const s = el("select", { ariaLabel: name }, ...options.map(([v, t]) => el("option", { value: v, selected: v === value }, t)));
    s.onchange = () => { mark(); set(s.value); changed(); }; return el("div", { className: "row2" }, el("label", {}, name), s);
  }
  const num = (name, get, set) => { const i = el("input", { type: "number", step: 0.05, min: 0, value: +get().toFixed(2), ariaLabel: name }); i.onchange = () => { mark(); set(Math.max(0, +i.value || 0)); changed(); }; return el("div", { className: "row2" }, el("label", {}, name), i); };
  const btn = (t, f, cls = "small") => { const b = el("button", { className: cls }, t); b.onclick = f; return b; };
  function inspect() {
    const b = block(); box.replaceChildren(); if (!b) return about();
    box.append(el("h3", {}, LANES.find((l) => l[0] === b.lane)[1]));
    const S = (n, k, lo, hi, st, u) => box.append(slider(n, () => b[k] || 0, (v) => { b[k] = v; }, lo, hi, st, u));
    if (b.lane === "walk" && !b.points) { S("Forward", "f", -1, 1, 0.05, ""); S("Left", "l", -1, 1, 0.05, ""); S("Turn", "turn", -1, 1, 0.05, ""); const w = app.robot.walks[a.walk].speed; box.append(el("p", { className: "note" }, `Full forward is about ${w.forward} mm a second here, and a full turn about ${w.turn}° a second. He has no way to know where he is, so distances will drift on the real robot.`)); }
    if (b.points) box.append(el("p", { className: "note" }, "Recorded from you driving. You can move it, cut it shorter or delete it."));
    if (b.lane === "head" && !b.points) {
      const R = { x: [-40, 40], y: [-40, 40], z: [-45, 55], roll: [-30, 30], pitch: [-30, 30], yaw: [-45, 45] }, N = { x: "Back", y: "Side", z: "Up", roll: "Tilt", pitch: "Nod", yaw: "Turn" };
      for (const n of AXES) box.append(slider(N[n], () => b.pose[n] || 0, (v) => { b.pose[n] = v; head = b.t + b.dur; drawHead(); }, R[n][0], R[n][1], 1, AXES.indexOf(n) < 3 ? " mm" : "°"));
      box.append(btn("Centre", () => { mark(); for (const n of AXES) b.pose[n] = 0; changed(); }));
    }
    if (b.lane === "move") { box.append(pick("Move", Object.keys(MOVES).map((m) => [m, m]), b.name, (v) => { b.name = v; b.dur = MOVES[v].dur; })); S("Size", "size", 0.1, 1.5, 0.05, "×"); }
    if (b.lane === "face") { box.append(pick("Eyes", MOODS.map((m) => [m, m[0].toUpperCase() + m.slice(1)]), b.mood, (v) => { b.mood = v; })); S("Look across", "gx", -4, 4, 0.5, ""); S("Look down", "gy", -2, 2, 0.5, ""); }
    if (b.lane === "say") { const L = app.lines(); box.append(pick("Line", Object.entries(L).map(([k, l]) => [k, l.text.length > 34 ? l.text.slice(0, 33) + "…" : l.text]), b.line, (v) => { b.line = v; })); if (!L[b.line] || !L[b.line].dur) box.append(el("p", { className: "note" }, "This line has no sound yet.")); }
    if (b.lane === "wait") box.append(el("p", { className: "note" }, "He stands still here until you press Continue. Use it for the moments you talk, so the timing is yours."));
    box.append(num("Starts at", () => b.t, (v) => { b.t = v; })); if (b.dur !== undefined) box.append(num("Lasts", () => b.dur, (v) => { b.dur = Math.max(0.1, v); }));
    box.append(el("div", { className: "btns" }, btn("Duplicate", () => { mark(); const c = copy(b); c.id = Math.max(...a.blocks.map((q) => q.id)) + 1; c.t = snap(blockEnd(b, secs())); a.blocks.push(c); sel = c.id; changed(); }), btn("Delete", del)));
  }
  function del() { if (!block()) return; mark(); a.blocks = a.blocks.filter((b) => b.id !== sel); sel = null; changed(); }

  // ---------- nothing selected: the animation, its problems, the robot ----------
  const probs = el("ul", { className: "probs" });
  function drawProblems() { if (!baked) return; probs.replaceChildren(...(baked.problems.length ? baked.problems.slice(0, 8).map((p) => { const l = el("li", { className: p.bad ? "bad" : "" }, el("button", {}, `${p.t.toFixed(1)} s`), " " + p.text); l.firstChild.onclick = () => { halt(); head = p.t; drawHead(); preview(); }; return l; }) : [el("li", { className: "good" }, "No problems found. This is a check in simulation, not a promise about the real robot.")])); }
  let link = null, sent = "", progress = "", armed = false;
  function about() {
    const name = el("input", { type: "text", value: a.name, ariaLabel: "Name", maxLength: 60 }); name.onchange = () => { mark(); a.name = name.value; changed(); };
    box.append(el("h3", {}, "Animation"), el("div", { className: "row2" }, el("label", {}, "Name"), name),
      pick("Walk", [["fast", "Fast (new)"], ["current", "Current"], ["smooth", "Smooth (slower)"]], a.walk, (v) => { a.walk = v; }),
      pick("Show desk", [["yes", "Yes"], ["no", "No"]], a.desk ? "yes" : "no", (v) => { a.desk = v === "yes"; }));
    const file = el("input", { type: "file", accept: ".json", hidden: true }); file.onchange = async () => { try { const d = JSON.parse(await file.files[0].text()); if (d.format !== "stewy-anim" || !Array.isArray(d.blocks)) throw 0; load(d); } catch (e) { say("That file isn't a Stewy animation."); } };
    const paste = btn("Copy as text", async () => { try { await navigator.clipboard.writeText(JSON.stringify(a)); say("Copied. Paste it into a file ending in .anim.json to keep it."); } catch (e) { say("The browser wouldn't copy it."); } });
    box.append(el("div", { className: "btns" }, btn("Save file", () => dl(`${slug()}.anim.json`, JSON.stringify(a, null, 1))), btn("Open file", () => file.click()), paste, file), el("h3", {}, "Checks"), probs); drawProblems(); robotBox();
  }
  const slug = () => a.name.toLowerCase().replace(/[^a-z0-9]+/g, "-").replace(/^-|-$/g, "") || "animation";
  function dl(name, body) { const u = URL.createObjectURL(new Blob([body])), l = el("a", { href: u, download: name }); l.click(); setTimeout(() => URL.revokeObjectURL(u), 2000); say("If no file appeared, this view blocks downloads. Use Copy as text."); }
  const note = el("p", { className: "note", role: "status" }); const say = (t) => { note.textContent = t; };
  function robotBox() {
    const r = el("div", { id: "robotbox" }); r.append(el("h3", {}, "Real robot")); box.append(r, note);
    if (!RobotLink.available) { r.append(el("p", { className: "note" }, "To play this on the real Stewy, open this page from its website in Chrome or Edge on a computer, and plug him in with USB. This browser or this view can't use USB."), btn("Save robot file", robotFile)); return; }
    const st = link ? link.state : "off", speed = el("select", { ariaLabel: "Speed" }, ...[25, 50, 75, 100].map((v) => el("option", { value: v }, `${v}% speed`))); speed.value = r.dataset.speed || robotBox.speed || 25; speed.onchange = () => { robotBox.speed = speed.value; };
    if (st === "off") r.append(el("p", { className: "note" }, "Untested on a real robot so far. Do the firmware's steps 1 to 4 first, keep him on a stand, and keep a hand on the motor power switch."), btn("Connect", async () => { link = link || new RobotLink(() => { if (!block()) inspect(); }); try { await link.connect(); } catch (e) { if (e.name !== "NotFoundError") say(e.message); } }), btn("Save robot file", robotFile));
    else {
      const now = JSON.stringify(a), fresh = sent === now;
      if (["standing", "playing", "waiting"].includes(st)) r.append(btn("STOP: motors go limp, he drops", () => link.stop(), "stop"));
      if (st === "waiting") r.append(btn("Continue", () => link.go(), "on"));
      if (st === "ready") r.append(btn(progress || (fresh ? "Sent" : "Send to Stewy"), upload), btn(armed ? "Yes, arms are clear" : "Go to home", () => { if (!armed) { armed = true; inspect(); return; } armed = false; link.home(); }));
      if (st === "standing") r.append(el("div", { className: "btns" }, speed, btn("Play on Stewy", () => link.play(speed.value), "on")), el("p", { className: "note" }, fresh ? "" : "You changed the animation since sending it. Stop, then send it again to play the new one."));
      r.append(el("pre", {}, link.log.slice(-4).join("\n")));
    }
  }
  function ready() { const b = rebake(), p = b.problems.find((q) => q.bad); if (p) { say(`Fix this first, at ${p.t.toFixed(1)} s: ${p.text}`); return null; } return b; }
  function robotFile() { const b = ready(); if (b) { dl(`${slug()}.stewy`, robotLines(b).join("\n") + "\n"); } }
  async function upload() { const b = ready(); if (!b || progress) return; const now = JSON.stringify(a); try { await link.upload(robotLines(b), (k) => { progress = `Sending ${Math.round(k * 100)}%`; if (!block()) inspect(); }); sent = now; } catch (e) { say(e.message); } progress = ""; inspect(); }

  // ---------- playing and recording ----------
  const playB = $("#tl-play"), recB = $("#tl-rec");
  const ui = () => { playB.textContent = waiting ? "Continue" : playing ? "Stop" : "Play"; playB.classList.toggle("on", playing); recB.textContent = rec ? "Stop recording" : "Record driving"; recB.classList.toggle("on", !!rec); };
  function play() {
    if (waiting) { waiting = false; ui(); app.go(); return; }
    if (playing) { halt(); return; }
    if (rec) record();
    const b = rebake(), from = head >= b.end - 0.1 ? 0 : head; playing = true; ui(); app.preview(null);
    app.play(b, { start: a.start, desk: a.desk, from, waits: $("#tl-waits").checked, onTick: (t) => { head = Math.min(t, b.end); drawHead(); const x = head * scale; if (x > scroll.scrollLeft + scroll.clientWidth - 40 || x < scroll.scrollLeft) scroll.scrollLeft = x - 60; }, onWait: () => { waiting = true; ui(); }, onEnd: () => { playing = waiting = false; ui(); } });
  }
  function halt() { if (playing) { playing = waiting = false; app.stop(); ui(); } }
  // Recording: drive him with the pad or keys and it becomes a walk block; move his head and it becomes a head block
  function record() {
    if (!rec) { halt(); app.preview(null); mark(); rec = { t0: app.time(), at: snap(head), walk: [], head: [], next: 0 }; app.touch(a); ui(); return; }
    const end = app.time() - rec.t0, r = rec; rec = null;
    const trim = (P, n) => { const live = P.map((p) => p.slice(1).some((v, i) => Math.abs(v - (n ? P[0][i + 1] : 0)) > 0.02)), i = live.indexOf(true), j = live.lastIndexOf(true); return i < 0 ? null : P.slice(Math.max(0, i - 1), n ? P.length : j + 2); };
    let id = a.blocks.reduce((m, q) => Math.max(m, q.id), 0);
    for (const [ln, P] of [["walk", trim(r.walk, 0)], ["head", trim(r.head, 1)]]) if (P && P.length > 1) { const s = P[0][0]; a.blocks.push({ id: ++id, lane: ln, t: +(r.at + s).toFixed(2), dur: +(P[P.length - 1][0] - s).toFixed(2), points: P.map((p) => [+(p[0] - s).toFixed(2), ...p.slice(1).map((v) => +v.toFixed(2))]) }); }
    head = r.at + end; ui(); changed();
  }
  function tick() { if (!rec) return; const t = app.time() - rec.t0; if (t < rec.next) return; rec.next = t + 0.05; const i = app.input(); rec.walk.push([t, ...i.steer]); rec.head.push([t, ...AXES.map((n) => i.pose[n])]); head = rec.at + t; drawHead(); if (t > 110) record(); }

  // ---------- wiring ----------
  playB.onclick = play; recB.onclick = record; $("#tl-start").onclick = () => { halt(); head = 0; scroll.scrollLeft = 0; drawHead(); preview(); };
  $("#tl-undo").onclick = () => step(undo, redo); $("#tl-redo").onclick = () => step(redo, undo);
  $("#tl-out").onclick = () => { scale = Math.max(10, scale / 1.3); drawBlocks(); }; $("#tl-in").onclick = () => { scale = Math.min(200, scale * 1.3); drawBlocks(); };
  const st = $("#tl-new"); for (const n of [...Object.keys(STARTERS), "Demo scene"]) st.append(el("option", { value: n }, n));
  st.onchange = async () => { const n = st.value; st.selectedIndex = 0; if (n === "Demo scene") { try { load(await (await fetch("scenes/demo.anim.json")).json()); } catch (e) { say("The demo didn't load."); } } else load(copy(STARTERS[n])); };
  function open(on) { $("#dock").hidden = !on; $("#build").classList.toggle("on", on); $("#build").textContent = on ? "Close the builder" : "Open the builder"; halt(); if (rec) record(); app.preview(null); app.resize(); if (on) { fit(); changed(); } }
  $("#build").onclick = () => open($("#dock").hidden); $("#tl-close").onclick = () => open(false);
  addEventListener("keydown", (e) => {
    if ($("#dock").hidden || /^(INPUT|SELECT|TEXTAREA)$/.test(e.target.tagName)) return;
    const k = e.key.toLowerCase(), mod = e.ctrlKey || e.metaKey;
    if (k === " ") { e.preventDefault(); play(); } else if (k === "delete" || k === "backspace") { e.preventDefault(); del(); }
    else if (mod && k === "z") { e.preventDefault(); if (e.shiftKey) step(redo, undo); else step(undo, redo); } else if (mod && k === "y") { e.preventDefault(); step(redo, undo); }
  });
  return { open, tick, load, play, get anim() { return a; }, get playing() { return playing; }, get waiting() { return waiting; }, get recording() { return !!rec; }, get baked() { return baked; }, rebake };
}
