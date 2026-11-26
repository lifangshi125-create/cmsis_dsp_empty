'use strict';
// Layout preview: the FPS counter over the bottom-row water test.
// 128x128, 8x8 text at (0,0), water row at the bottom (4 px tall, 32 cells).
const fs = require('fs');
const zlib = require('zlib');

const W = 128, H = 128, SCALE = parseInt(process.env.SCALE || '4', 10);
const OUT = process.env.OUT || 'fps_preview.png';
const FPS = process.env.FPS || '087';
const BG = [0, 0, 0], WATER = [0, 120, 255], TEXT = [255, 255, 255];

const FONT = {
    F: [0x7E, 0x60, 0x60, 0x7C, 0x60, 0x60, 0x60, 0x00],
    P: [0x7C, 0x66, 0x66, 0x7C, 0x60, 0x60, 0x60, 0x00],
    S: [0x3C, 0x66, 0x60, 0x3C, 0x06, 0x66, 0x3C, 0x00],
    0: [0x3C, 0x66, 0x6E, 0x76, 0x66, 0x66, 0x3C, 0x00],
    1: [0x18, 0x38, 0x18, 0x18, 0x18, 0x18, 0x7E, 0x00],
    2: [0x3C, 0x66, 0x06, 0x0C, 0x30, 0x60, 0x7E, 0x00],
    3: [0x3C, 0x66, 0x06, 0x1C, 0x06, 0x66, 0x3C, 0x00],
    4: [0x0C, 0x1C, 0x3C, 0x6C, 0x7E, 0x0C, 0x0C, 0x00],
    5: [0x7E, 0x60, 0x7C, 0x06, 0x06, 0x66, 0x3C, 0x00],
    6: [0x1C, 0x30, 0x60, 0x7C, 0x66, 0x66, 0x3C, 0x00],
    7: [0x7E, 0x66, 0x06, 0x0C, 0x18, 0x18, 0x18, 0x00],
    8: [0x3C, 0x66, 0x66, 0x3C, 0x66, 0x66, 0x3C, 0x00],
    9: [0x3C, 0x66, 0x66, 0x3E, 0x06, 0x0C, 0x38, 0x00],
    R: [0x7C, 0x66, 0x66, 0x7C, 0x6C, 0x66, 0x66, 0x00],
    '-': [0x00, 0x00, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00],
    ' ': [0, 0, 0, 0, 0, 0, 0, 0],
};

const img = new Uint8Array(W * H * 3);
function setPx(x, y, c) {
    if (x < 0 || x >= W || y < 0 || y >= H) return;
    const o = (y * W + x) * 3;
    img[o] = c[0]; img[o + 1] = c[1]; img[o + 2] = c[2];
}
function text(x, y, s) {
    for (const ch of s) {
        const g = FONT[ch];
        if (g) for (let r = 0; r < 8; r++)
            for (let c = 0; c < 8; c++)
                if (g[r] & (0x80 >> c)) setPx(x + c, y + r, TEXT);
        x += 8;
    }
}
/* water row: bottom 4 px, 32 cells of 4 px */
for (let x = 0; x < W; x++)
    for (let y = H - 4; y < H; y++) setPx(x, y, WATER);
text(0, 0, 'FPS');
text(24, 0, FPS);
text(56, 0, 'R');
text(64, 0, process.env.REL || '0123');

const iw = W * SCALE, ih = H * SCALE;
const raw = Buffer.alloc((iw * 3 + 1) * ih);
let o = 0;
for (let y = 0; y < ih; y++) {
    raw[o++] = 0;
    for (let x = 0; x < iw; x++) {
        const p = ((y / SCALE | 0) * W + (x / SCALE | 0)) * 3;
        raw[o++] = img[p]; raw[o++] = img[p + 1]; raw[o++] = img[p + 2];
    }
}
const chunk = (type, data) => {
    const len = Buffer.alloc(4); len.writeUInt32BE(data.length);
    const td = Buffer.concat([Buffer.from(type, 'ascii'), data]);
    const crc = Buffer.alloc(4); crc.writeUInt32BE(zlib.crc32(td) >>> 0);
    return Buffer.concat([len, td, crc]);
};
const ihdr = Buffer.alloc(13);
ihdr.writeUInt32BE(iw, 0); ihdr.writeUInt32BE(ih, 4);
ihdr[8] = 8; ihdr[9] = 2;
const png = Buffer.concat([
    Buffer.from([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]),
    chunk('IHDR', ihdr),
    chunk('IDAT', zlib.deflateSync(raw)),
    chunk('IEND', Buffer.alloc(0)),
]);
fs.writeFileSync(OUT, png);
console.log(`${OUT}: FPS ${FPS} at (0,0), water row at the bottom`);
