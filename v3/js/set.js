// The desk a scene plays on: drawn only, nothing here is in the physics. Millimetres, z up.
export function buildSet(sc) {
  const g = new THREE.Group();
  const mat = (hex, o = {}) => new THREE.MeshStandardMaterial({ color: new THREE.Color(hex).convertSRGBToLinear(), roughness: 0.65, ...o });
  const box = (w, d, h, m, x, y, z, parent = g) => {
    const o = new THREE.Mesh(new THREE.BoxGeometry(w, d, h), m);
    o.position.set(x, y, z); o.castShadow = o.receiveShadow = true; parent.add(o); return o;
  };
  // desk top, just above the page's floor so the robot still stands on z = 0
  const wood = document.createElement("canvas"); wood.width = 512; wood.height = 1024;
  const c = wood.getContext("2d");
  c.fillStyle = "#c49a63"; c.fillRect(0, 0, 512, 1024);
  let r = 7; const rnd = () => (r = (r * 16807) % 2147483647) / 2147483647;
  for (let i = 0; i < 170; i++) {
    const x0 = rnd() * 512, a = 1 + rnd() * 4, f = 0.004 + rnd() * 0.006, p = rnd() * 6;
    c.strokeStyle = `rgba(120,78,38,${0.06 + rnd() * 0.16})`; c.lineWidth = 0.6 + rnd() * 1.8; c.beginPath();
    for (let y = 0; y <= 1024; y += 16) c.lineTo(x0 + a * Math.sin(y * f + p), y);
    c.stroke();
  }
  const tex = new THREE.CanvasTexture(wood); tex.encoding = THREE.sRGBEncoding; tex.anisotropy = 8;
  const top = new THREE.Mesh(new THREE.PlaneGeometry(760, 1800), new THREE.MeshStandardMaterial({ map: tex, roughness: 0.6 }));
  top.position.set(120, 0, 0.4); top.receiveShadow = true; g.add(top);
  // monitor, facing JD (-x), showing a made-up game
  const [mx, my] = sc.places.monitor, black = mat(0x1b1c20);
  const mon = new THREE.Group(); mon.position.set(mx, my, 250); g.add(mon);
  box(22, 600, 350, black, 0, 0, 0, mon);
  box(40, 60, 90, black, 20, 0, -205, mon); box(170, 220, 8, black, 20, 0, -246, mon);
  const s = document.createElement("canvas"); s.width = 960; s.height = 540;
  const k = s.getContext("2d");
  const sky = k.createLinearGradient(0, 0, 0, 540); sky.addColorStop(0, "#1b2350"); sky.addColorStop(1, "#f08a5d");
  k.fillStyle = sky; k.fillRect(0, 0, 960, 540);
  k.fillStyle = "#ffd59e"; k.beginPath(); k.arc(660, 330, 70, 0, 7); k.fill();
  for (const [col, base, amp] of [["#5b3a6b", 350, 60], ["#3a2950", 410, 45], ["#241a38", 470, 25]]) {
    k.fillStyle = col; k.beginPath(); k.moveTo(0, 540);
    for (let x = 0; x <= 960; x += 12) k.lineTo(x, base - amp * Math.abs(Math.sin(x * 0.008 + base)));
    k.lineTo(960, 540); k.fill();
  }
  k.fillStyle = "#101018"; for (const [x, y, w] of [[90, 380, 210], [380, 320, 150], [610, 400, 240]]) k.fillRect(x, y, w, 20);
  k.fillStyle = "#e0fd2c"; k.fillRect(430, 282, 26, 38);
  k.fillStyle = "#a12767"; for (const x of [650, 710, 770]) k.fillRect(x, 366, 32, 34);
  k.fillStyle = "#ffffff"; k.font = "600 30px sans-serif"; k.fillText("SCORE 0040", 30, 50); k.fillText("LIVES 1", 800, 50);
  const st = new THREE.CanvasTexture(s); st.encoding = THREE.sRGBEncoding;
  const scr = new THREE.Mesh(new THREE.PlaneGeometry(584, 334), new THREE.MeshBasicMaterial({ map: st, toneMapped: false }));
  const basis = new THREE.Matrix4().makeBasis(new THREE.Vector3(0, -1, 0), new THREE.Vector3(0, 0, 1), new THREE.Vector3(-1, 0, 0));
  scr.applyMatrix4(basis); scr.position.set(-11.6, 0, 0); mon.add(scr);
  // keyboard and mouse in front of JD
  const [kx, ky] = sc.places.keyboard, kb = new THREE.Group(); kb.position.set(kx, ky, 0); g.add(kb);
  box(108, 300, 18, mat(0x141517), 0, 0, 10, kb);
  const cap = mat(0x2a2d33), esc = mat(0xa12767);
  for (let a = 0; a < 5; a++) for (let b = 0; b < 14; b++) box(16, 17, 7, a === 0 && b === 0 ? esc : cap, 40 - a * 20, 136 - b * 21, 22, kb);
  const mouse = new THREE.Mesh(new THREE.SphereGeometry(1, 24, 16), mat(0x1d1e22)); mouse.scale.set(52, 30, 24);
  mouse.position.set(kx, ky - 205, 6); mouse.castShadow = true; g.add(mouse);
  return g;
}
