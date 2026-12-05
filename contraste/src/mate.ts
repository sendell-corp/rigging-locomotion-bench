// Ayudas de cuaterniones (x, y, z, w) y vectores, sin three.js para que el banco corra en Node puro.
// Unión fiel de los math.ts de los dos orígenes (referencia/tobillo/src/math.ts y referencia/ragdoll/src/math.ts; sus
// 34 primeras líneas son idénticas): mismas expresiones, mismo orden de operaciones, para que las cifras salgan iguales
// bit a bit. Del ragdoll: `swingTwistDeg`; del tobillo: `rotAxis` e `inertiaTensor`. Solo cambian los comentarios.
export type Q = [number, number, number, number];
export type V = [number, number, number];

export const qmul = (a: Q, b: Q): Q => [
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
];
export const qconj = (a: Q): Q => [-a[0], -a[1], -a[2], a[3]];
export const qnorm = (a: Q): Q => { const l = Math.hypot(a[0], a[1], a[2], a[3]) || 1; return [a[0] / l, a[1] / l, a[2] / l, a[3] / l]; };
export const qaxis = (ax: V, ang: number): Q => { const s = Math.sin(ang / 2); return [ax[0] * s, ax[1] * s, ax[2] * s, Math.cos(ang / 2)]; };
export const qrot = (q: Q, v: V): V => { const r = qmul(qmul(q, [v[0], v[1], v[2], 0]), qconj(q)); return [r[0], r[1], r[2]]; };
export const cross = (a: V, b: V): V => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const dot = (a: V, b: V) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const add = (a: V, b: V): V => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a: V, b: V): V => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a: V, s: number): V => [a[0] * s, a[1] * s, a[2] * s];
export const len = (a: V) => Math.hypot(a[0], a[1], a[2]);
export const normalize = (a: V): V => scale(a, 1 / (len(a) || 1));

/** Cuaternión de la rotación cuyas columnas son los ejes ortonormales x, y, z. */
export function qFromAxes(x: V, y: V, z: V): Q {
    const m00 = x[0], m10 = x[1], m20 = x[2], m01 = y[0], m11 = y[1], m21 = y[2], m02 = z[0], m12 = z[1], m22 = z[2];
    const tr = m00 + m11 + m22;
    let q: Q;
    if (tr > 0) { const s = Math.sqrt(tr + 1) * 2; q = [(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, s / 4]; }
    else if (m00 > m11 && m00 > m22) { const s = Math.sqrt(1 + m00 - m11 - m22) * 2; q = [s / 4, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s]; }
    else if (m11 > m22) { const s = Math.sqrt(1 + m11 - m00 - m22) * 2; q = [(m01 + m10) / s, s / 4, (m12 + m21) / s, (m02 - m20) / s]; }
    else { const s = Math.sqrt(1 + m22 - m00 - m11) * 2; q = [(m02 + m20) / s, (m12 + m21) / s, s / 4, (m10 - m01) / s]; }
    return qnorm(q);
}

/** Descomposición swing-twist sobre el eje X local (q = swing · twist), la misma que usa Jolt en SwingTwist y SixDOF.
 *  Grados: giro sobre X y el columpio como dos ángulos sobre Y y Z (2·atan2(swing.y, swing.w), 2·atan2(swing.z, swing.w)),
 *  la parametrización «pirámide». */
export function swingTwistDeg(q: Q): { twist: number; swingY: number; swingZ: number } {
    if (q[3] < 0) q = [-q[0], -q[1], -q[2], -q[3]];
    const tl = Math.hypot(q[0], q[3]);
    const twist: Q = tl < 1e-9 ? [0, 0, 0, 1] : [q[0] / tl, 0, 0, q[3] / tl];
    let sw = qmul(q, qconj(twist));
    if (sw[3] < 0) sw = [-sw[0], -sw[1], -sw[2], -sw[3]];
    const D = 180 / Math.PI;
    return { twist: 2 * Math.atan2(twist[0], twist[3]) * D, swingY: 2 * Math.atan2(sw[1], sw[3]) * D, swingZ: 2 * Math.atan2(sw[2], sw[3]) * D };
}

/** Generador pseudoaleatorio pequeño y determinista (mulberry32). */
export function rng(seed: number) {
    let a = seed >>> 0;
    return () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
}

/** Giro de v alrededor del eje unitario ax un ángulo a (Rodrigues). */
export const rotAxis = (ax: V, a: number, v: V): V => {
    const c = Math.cos(a), s = Math.sin(a), k = dot(ax, v) * (1 - c), x = cross(ax, v);
    return [v[0] * c + x[0] * s + ax[0] * k, v[1] * c + x[1] * s + ax[1] * k, v[2] * c + x[2] * s + ax[2] * k];
};

/** Tensor de inercia 3×3 R·diag(d)·Rᵀ para los momentos principales d sobre los ejes de la rotación q (x, y, z, w). */
export type M3 = [V, V, V];
export function inertiaTensor(d: V, q: Q): M3 {
    const ax = [qrot(q, [1, 0, 0]), qrot(q, [0, 1, 0]), qrot(q, [0, 0, 1])];
    const m: M3 = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let k = 0; k < 3; k++) for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) m[i][j] += d[k] * ax[k][i] * ax[k][j];
    return m;
}
