'use strict';
/* Exact port of the dropStep integer math (bowl version). */
const frshr = (v, s) => (v >= 0) ? ((v + (1 << (s - 1))) >> s)
                                  : -(((-v) + (1 << (s - 1))) >> s);
const clamp = (v, lo, hi) => (v < lo ? lo : (v > hi ? hi : v));
const VMAX = 1024;
const DAMP = parseInt(process.env.DAMP || '250', 10);
const K = parseInt(process.env.K || '2', 10); /* Q8.8 spring */
let px = 4224, py = 2176, vx = 0, vy = 0; /* start (66,34) px */
const ROLL = parseInt(process.env.ROLL || '0', 10);
const PITCH = parseInt(process.env.PITCH || '0', 10);
const dead = 30, step = 3;
let rel = ROLL, relP = PITCH;
if (rel > -dead && rel < dead) rel = 0;
if (relP > -dead && relP < dead) relP = 0;
rel = ((rel / step) | 0) * step;
relP = ((relP / step) | 0) * step;
const GAINX = parseInt(process.env.GAINX || '419', 10);
const gx = -(((rel * GAINX / 10000) | 0));
const gy = ((relP * 419 / 10000) | 0);
const CX = 16 * 256, CY = 16 * 256;
console.log(`roll=${ROLL} pitch=${PITCH} K=${K} -> g=(${gx},${gy})`);
let wallHits = 0;
for (let f = 1; f <= 200; f++) {
    const ax = gx - frshr((px - CX) * K, 8);
    const ay = gy - frshr((py - CY) * K, 8);
    vx = clamp(vx + ax, -VMAX, VMAX);
    vy = clamp(vy + ay, -VMAX, VMAX);
    vx = frshr(vx * DAMP, 8);
    vy = frshr(vy * DAMP, 8);
    if (vx > -4 && vx < 4) vx = 0; if (vy > -4 && vy < 4) vy = 0;
    px += vx; py += vy;
    if (px < 128) { px = 128; vx = 0; wallHits++; } else if (px > 32 * 256 - 128) { px = 32 * 256 - 128; vx = 0; wallHits++; }
    if (py < 128) { py = 128; vy = 0; wallHits++; } else if (py > 32 * 256 - 128) { py = 32 * 256 - 128; vy = 0; wallHits++; }
    if (f % 20 === 0) {
        console.log(`  f${f}: pixel=(${px >> 6}, ${py >> 6}) v=(${vx}, ${vy})`);
    }
}
console.log(`wall hits: ${wallHits}`);
