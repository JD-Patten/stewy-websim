// Talks to the real robot over a USB cable (Web Serial: Chrome or Edge on a computer).
// The firmware is "step 5": it takes an animation as lines of text, checks it, and plays it on "play <percent>".
// While its motors are on, any character it receives stops them. That is what stop() sends.
export class RobotLink {
  constructor(onChange) { this.onChange = onChange; this.port = null; this.state = "off"; this.log = []; this.waiter = null; }
  static get available() { return "serial" in navigator; }
  set(state, text) { this.state = state; if (text) { this.log.push(text); if (this.log.length > 60) this.log.shift(); } this.onChange(state, text); }
  async connect() {
    this.port = await navigator.serial.requestPort();
    await this.port.open({ baudRate: 115200, bufferSize: 4096 });
    this.writer = this.port.writable.getWriter(); this.read();
    this.set("connecting", "Connected. Waiting for Stewy to answer.");
    for (let i = 0; i < 6; i++) { const r = await this.ask("hello", 900).catch(() => null); if (r && r.startsWith("ok stewy")) { this.set("ready", "Stewy answered. Motors are off."); return; } }
    this.set("connecting", "No answer. Is the step 5 program loaded on the ESP32?");
  }
  async read() {
    const dec = new TextDecoder(); let buf = "";
    try {
      this.reader = this.port.readable.getReader();
      while (true) {
        const { value, done } = await this.reader.read(); if (done) break;
        buf += dec.decode(value, { stream: true }); let i;
        while ((i = buf.indexOf("\n")) >= 0) { const s = buf.slice(0, i).trim(); buf = buf.slice(i + 1); if (s) this.line(s); }
      }
    } catch (e) { /* unplugged */ }
    this.port = null; if (this.waiter) this.waiter.no(new Error("disconnected")); this.set("off", "Disconnected.");
  }
  line(s) {
    if (/^(ok|bad)\b/.test(s) && this.waiter) { const w = this.waiter; this.waiter = null; w.yes(s); if (s === "ok") return; }
    if (s.startsWith("ok home") || s.startsWith("ok finished")) this.set("standing", s.startsWith("ok home") ? "Standing at home, motors on." : "Finished. Standing, motors on.");
    else if (s.startsWith("ok playing")) this.set("playing", s.slice(3));
    else if (s.startsWith("ok motors off")) this.set("ready", "Motors are off.");
    else if (s.startsWith("Waiting")) this.set("waiting", "Waiting for you. Press Continue.");
    else this.set(this.state, s);
  }
  send(s) { return this.writer.write(new TextEncoder().encode(s)); }
  ask(s, ms = 3000) {
    return new Promise((yes, no) => {
      const w = this.waiter = { yes: (r) => { clearTimeout(t); yes(r); }, no: (e) => { clearTimeout(t); no(e); } };
      const t = setTimeout(() => { if (this.waiter === w) this.waiter = null; no(new Error("Stewy didn't answer in time.")); }, ms);
      this.send(s + "\n");
    });
  }
  async upload(lines, progress) {
    for (let i = 0; i < lines.length; i++) {
      const r = await this.ask(lines[i]); if (!r.startsWith("ok")) throw new Error(r.replace(/^bad /, "Stewy refused it: "));
      if (i % 10 === 0) progress(i / lines.length);
    }
    progress(1);
  }
  home() { return this.send("home\n"); }
  play(pct) { return this.send(`play ${pct}\n`); }
  go() { return this.send(" "); }
  stop() { return this.send("x"); }
}
