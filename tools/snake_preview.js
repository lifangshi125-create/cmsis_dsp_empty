'use strict';
// Layout preview of the snake game, using the same geometry/colours as the
// firmware: 128x128, 8x8 cells, top 8 px for the score text.
const fs = require('fs');
const zlib = require('zlib');

const W = 128, H = 128, SCALE = parseInt(process.env.SCALE || '4', 10);
const OUT = process.env.OUT || 'snake_preview.png';
const BG = [0, 0, 0], BODY = [0, 180, 0], HEAD = [160, 255, 160],
      FOOD = [255, 60, 60], TEXT = [255, 255, 255];

/* glyphs copied from the firmware font (bit7 = leftmost) */
const FONT = {
    S: [0x3C, 0x66, 0x60, 0x3C, 0x06, 0x66, 0x3C, 0x00],
    0: [0x3C, 0x66, 0x6E, 0x76, 0x66, 0x66, 0x3C, 0x00],
    1: [0x18, 0x38, 0x18, 0x18, 0x18, 0x18, 0x7E, 0x00],
    2: [0x3C, 0x66, 0x06, 0x0C, 0x30, 0x60, 0x7E, 0x00],
    3: [0x3C, 0x66, 0x06, 0x1C, 0x06, 0x66, 0x3C, 0x00],
    ' ': [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
};

const img = new Uint8Array(W * H * 3); /* RGB, 0 = black */
function setPx(x, y, c) {
    if (x < 0 || x >= W || y < 0 || y >= H) return;
    const o = (y * W + x) * 3;
    img[o] = c[0]; img[o + 1] = c[1]; img[o + 2] = c[2];
}
function cell(cx, cy, c) {
    for (let y = 0; y < 8; y++)
        for (let x = 0; x < 8; x++)
            setPx(cx * 8 + x, 8 + cy * 8 + y, c);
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

/* mid-game pose: score 3, seven body cells, food at (12,10) */
text(0, 0, 'S');
text(16, 0, '  3');
const body = [[6, 9], [7, 9], [7, 8], [8, 8], [8, 7], [9, 7]];
for (const [x, y] of body) cell(x, y, BODY);
cell(10, 7, HEAD);
cell(12, 10, FOOD);

/* scale up */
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
console.log(`${OUT}: 16x15 playfield, score row, snake + food, ${SCALE}x scale`);
