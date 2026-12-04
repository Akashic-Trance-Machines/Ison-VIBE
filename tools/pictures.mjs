// SPDX-License-Identifier: MPL-2.0
// The pictures for the README, the hub and the VIBE's menu, made by the firmware itself:
//   node tools/pictures.mjs dist/ison.wasm
// -> docs/img/vibe-play.png (the display), docs/img/vibe-stage.png (the stage), docs/img/vibe-card.png (the hub's
//    square card) and ison/icon.png (the VIBE menu's 16:9 tile: the stereo field, no text).
import fs from 'fs';
import zlib from 'zlib';

const wasm = process.argv[2] || 'dist/ison.wasm';
const sr = 48000, block = 128;
let inst;
inst = new WebAssembly.Instance(new WebAssembly.Module(fs.readFileSync(wasm)), { env: {
  vibe_host_log: () => {}, vibe_host_request: () => {},
  vibe_host_store: (op) => (op === 1 ? 0 : -1),
} });
const e = inst.exports;
e.vibe_wasm_init(sr);
const ev = (type, id, down, value = 0) => e.vibe_wasm_event(type, id, down, value, 0);
const press = (b) => { ev(3, b, 1); ev(3, b, 0); };
const run = (s) => { for (let i = 0; i < s * sr / block; i++) { e.vibe_wasm_audio(block, 0); if (i % 12 === 0) e.vibe_wasm_draw(); } };

// a full sound: Glass Choir (pad 13), 24 singers, the choir and the swarm wide open
ev(1, 12, 1, 1); ev(1, 12, 0, 0);
run(1);
press(11); press(3); ev(4, 0, 0, 40); ev(4, 1, 0, 100);   // VOWEL · SINGERS: 24, CHOIR full
press(10); press(1); ev(4, 2, 0, 60);                       // SOUND · OSC: SWARM up (A)
press(16);                                                   // the playing page
run(9);

const rgb = (ptr, w, h) => {
  const px = new Uint16Array(e.memory.buffer, ptr, w * h), out = Buffer.alloc(w * h * 3);
  for (let i = 0; i < w * h; i++) { const v = px[i]; out[i * 3] = (v >> 11) << 3; out[i * 3 + 1] = ((v >> 5) & 63) << 2; out[i * 3 + 2] = (v & 31) << 3; }
  return out;
};
function png(data, w, h, file) {
  const raw = Buffer.alloc(h * (w * 3 + 1));
  for (let y = 0; y < h; y++) data.copy(raw, y * (w * 3 + 1) + 1, y * w * 3, (y + 1) * w * 3);
  const tab = []; for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1; tab[n] = c >>> 0; }
  const crc = (b) => { let r = -1; for (const x of b) r = tab[(r ^ x) & 255] ^ (r >>> 8); return (r ^ -1) >>> 0; };
  const chunk = (ty, d) => { const l = Buffer.alloc(4); l.writeUInt32BE(d.length); const td = Buffer.concat([Buffer.from(ty), d]); const c = Buffer.alloc(4); c.writeUInt32BE(crc(td)); return Buffer.concat([l, td, c]); };
  const ih = Buffer.alloc(13); ih.writeUInt32BE(w, 0); ih.writeUInt32BE(h, 4); ih[8] = 8; ih[9] = 2;
  fs.writeFileSync(file, Buffer.concat([Buffer.from([137, 80, 78, 71, 13, 10, 26, 10]), chunk('IHDR', ih), chunk('IDAT', zlib.deflateSync(raw, { level: 9 })), chunk('IEND', Buffer.alloc(0))]));
}

fs.mkdirSync('docs/img', { recursive: true });
const disp = rgb(e.vibe_wasm_draw(), 480, 320);
png(disp, 480, 320, 'docs/img/vibe-play.png');
const si = new Uint16Array(e.memory.buffer, e.vibe_wasm_stage_info(), 2);
const sw = si[0] || 960, sh = si[1] || 540;
png(rgb(e.vibe_wasm_stage_draw(), sw, sh), sw, sh, 'docs/img/vibe-stage.png');

// the icon: the stereo field seen from above – the swarm on the outer arc, the choir on the inner, some breathing in
function canvas(w, h, bg) { const b = Buffer.alloc(w * h * 3); for (let i = 0; i < w * h; i++) { b[i * 3] = bg >> 16; b[i * 3 + 1] = (bg >> 8) & 255; b[i * 3 + 2] = bg & 255; } return { w, h, b }; }
function disc(c, cx, cy, r, col, a = 1, hole = 0) {
  for (let y = Math.floor(cy - r - 1); y <= cy + r + 1; y++) for (let x = Math.floor(cx - r - 1); x <= cx + r + 1; x++) {
    if (x < 0 || y < 0 || x >= c.w || y >= c.h) continue;
    const d = Math.hypot(x + 0.5 - cx, y + 0.5 - cy);
    let k = Math.min(1, Math.max(0, r - d + 0.5));
    if (hole) k *= Math.min(1, Math.max(0, d - hole + 0.5));
    k *= a;
    if (k <= 0) continue;
    const o = (y * c.w + x) * 3;
    c.b[o] += ((col >> 16) - c.b[o]) * k; c.b[o + 1] += (((col >> 8) & 255) - c.b[o + 1]) * k; c.b[o + 2] += ((col & 255) - c.b[o + 2]) * k;
  }
}
function field(c, cx, cy, R, s) {
  let seed = 7; const rnd = () => ((seed = (seed * 1103515245 + 12345) >>> 0) / 4294967296);
  for (const [rr, col, n] of [[R, 0xFAA84C, 26], [R * 0.66, 0x61D6DB, 22]])
    for (let i = 0; i < n; i++) {
      const ang = (-70 + 140 * (i + 0.5) / n + (rnd() - 0.5) * 6) * Math.PI / 180, rad = rr * (0.93 + rnd() * 0.12);
      const x = cx + Math.sin(ang) * rad, y = cy - Math.cos(ang) * rad, g = 0.35 + rnd() * 0.65, r = (5 + 9 * Math.sqrt(g)) * s;
      const breath = col === 0x61D6DB ? rnd() : 1, ring = col === 0x61D6DB && breath < 0.18;
      disc(c, x, y, r * 2.1, col, 0.12);
      disc(c, x, y, r, col, ring ? 1 : 0.35 + 0.65 * breath, ring ? r - 3.5 * s : 0);
    }
  disc(c, cx, cy, 11 * s, 0xE6E6EC);
}
const icon = canvas(960, 540, 0x0E0E12);
field(icon, 480, 505, 430, 1.3);
png(icon.b, 960, 540, 'ison/icon.png');

// the hub's card: square – the field above, the display below
const card = canvas(480, 480, 0x0E0E12);
field(card, 240, 150, 128, 0.42);
for (let y = 0; y < 320; y++) disp.copy(card.b, ((y + 160) * 480) * 3, y * 480 * 3, (y + 1) * 480 * 3);
png(card.b, 480, 480, 'docs/img/vibe-card.png');
console.log('docs/img/vibe-play.png, docs/img/vibe-stage.png, docs/img/vibe-card.png, ison/icon.png');
