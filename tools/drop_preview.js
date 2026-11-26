'use strict';
// Single-drop mode preview: the LCD is 128x128 and the drop is now an 8x12
// stick figure. DOT is the figure CENTRE in LCD pixels. Each LCD pixel is
// drawn as SCALE x SCALE in the PNG so the figure is visible here; on the
// real panel it is the actual 8x12 sprite.
const fs = require('fs');
const zlib = require('zlib');

const W = 128, H = 128, SCALE = parseInt(process.env.SCALE || '4', 10);
const DOT = process.env.DOT || '64,64';
const OUT = process.env.OUT || 'drop_preview.png';
const [dx, dy] = DOT.split(',').map(Number);

/* rotated 90 deg to the right: 12x8, bit 11 is the leftmost pixel */
const SPRITE = [
    0x010, 0xC10, 0x317, 0x0FF, 0x0FF, 0x317, 0xC10, 0x010,
];
const sx0 = Math.max(0, Math.min(W - 12, dx - 6));
const sy0 = Math.max(0, Math.min(H - 8, dy - 4));

const iw = W * SCALE, ih = H * SCALE;
const raw = Buffer.alloc((iw * 3 + 1) * ih);
let o = 0;
for (let y = 0; y < ih; y++) {
    raw[o++] = 0;
    for (let x = 0; x < iw; x++) {
        const px = (x / SCALE | 0), py = (y / SCALE | 0);
        let on = false;
        const c = px - sx0, r = py - sy0;
        if (c >= 0 && c < 12 && r >= 0 && r < 8) {
            on = (SPRITE[r] & (0x800 >> c)) !== 0;
        }
        const col = on ? [0, 120, 255] : [0, 0, 0];
        raw[o++] = col[0]; raw[o++] = col[1]; raw[o++] = col[2];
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
console.log(`${OUT}: figure centre (${dx}, ${dy}), 12x8 sprite, ${SCALE}x scale`);
