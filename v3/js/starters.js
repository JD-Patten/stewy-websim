// Ready-made animations to start from. The demo scene is a file of its own: scenes/demo.anim.json
const A = (name, blocks, more = {}) => ({ format: "stewy-anim", v: 1, name, walk: "smooth", start: [0, 0, 0], desk: false, ...more, blocks: blocks.map((b, i) => ({ id: i + 1, ...b })) });
const pose = (t, dur, p) => ({ lane: "head", t, dur, pose: { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0, ...p } });
export const STARTERS = {
  Blank: A("New animation", []),
  "Say hi": A("Say hi", [
    { lane: "walk", t: 0.3, dur: 1.8, f: 0.8, l: 0, turn: 0 }, { lane: "face", t: 0, dur: 2.6, mood: "neutral", gx: 0, gy: 0 },
    pose(3, 0.5, { z: 10, roll: 9 }), { lane: "face", t: 2.9, dur: 3.2, mood: "happy", gx: 0, gy: 0 }, { lane: "say", t: 3.3, line: "hey" }, pose(5.6, 0.5, {})]),
  Yes: A("Yes", [{ lane: "face", t: 0, dur: 2.2, mood: "happy", gx: 0, gy: 0 }, { lane: "move", t: 0.2, dur: 1.8, name: "Nod", size: 0.9 }]),
  No: A("No", [{ lane: "face", t: 0, dur: 2.2, mood: "squint", gx: 0, gy: 0 }, { lane: "move", t: 0.2, dur: 2.2, name: "Shake", size: 0.6 }]),
  Curious: A("Curious", [
    { lane: "face", t: 0, dur: 4.4, mood: "curious", gx: 0, gy: 0 }, pose(0.2, 0.6, { yaw: 22, roll: 8 }), pose(1.7, 0.7, { yaw: -22, roll: -8 }), pose(3.3, 0.6, {})]),
  Dance: A("Dance", [
    { lane: "face", t: 0, dur: 9, mood: "happy", gx: 0, gy: 0 }, { lane: "move", t: 0.3, dur: 4, name: "Dance", size: 0.8 },
    { lane: "walk", t: 4.8, dur: 1.6, f: 0, l: 0, turn: 0.8 }, { lane: "walk", t: 6.4, dur: 1.6, f: 0, l: 0, turn: -0.8 }]),
};
