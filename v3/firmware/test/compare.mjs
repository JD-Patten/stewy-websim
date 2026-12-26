// node compare.mjs : the ESP32 drawing code against the page's, on 3000 random looks in a row
import { execFileSync } from "node:child_process"; import { readFileSync, writeFileSync, mkdtempSync } from "node:fs"; import { join, dirname } from "node:path"; import { fileURLToPath } from "node:url"; import { tmpdir } from "node:os";
const here = dirname(fileURLToPath(import.meta.url)), tmp = mkdtempSync(join(tmpdir(), "eyes-"));
writeFileSync(join(tmp, "lcd.mjs"), readFileSync(join(here, "../../js/lcd.js")));
const { drawEyes, LcdPacker, LCD_MOODS, BYTE_S } = await import(join(tmp, "lcd.mjs"));
execFileSync("g++", ["-O2", "-o", join(tmp, "t"), join(here, "test.cpp")]);
let s = 5; const rnd = () => (s = (s * 16807) % 2147483647) / 2147483647, M = Object.values(LCD_MOODS), looks = [];
for (let i = 0; i < 3000; i++) { const m = M[Math.floor(rnd() * 5)]; looks.push([m.rx, Math.max(0.45, m.ry * (rnd() < 0.3 ? rnd() : 1)), m.smile * rnd(), m.lid * rnd(), rnd() * 16 - 8, rnd() * 3 - 1.5]); }
const out = execFileSync(join(tmp, "t"), { input: looks.map((l) => l.join(" ")).join("\n"), maxBuffer: 1e8, stdio: ["pipe", "pipe", "inherit"] }).toString().trim().split("\n");
const p = new LcdPacker(); let bad = 0, bytes = 0, worst = 0, lost = 0;
looks.forEach(([rx, ry, smile, lid, x, y], i) => { const n = p.pack(drawEyes({ rx, ry, smile, lid, x, y })); let h = n + " "; for (let k = 0; k < 32; k++) for (let j = 0; j < 8; j++) h += p.row(k, j).toString(16).padStart(2, "0"); if (h !== out[i]) bad++; lost += p.lost > 0; bytes += n; worst = Math.max(worst, n); });
console.log(`${looks.length} looks: ${bad} differ, ${lost} needed more than 8 shapes; ${(bytes / looks.length).toFixed(0)} bytes on average, ${worst} at most (${(worst * BYTE_S * 1000).toFixed(0)} ms)`);
process.exit(bad ? 1 : 0);
