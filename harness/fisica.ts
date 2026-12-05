// Etapa 4 (pistas L/T), v2: plausibilidad física y equilibrio con Contraste sobre Jolt.
// Un ragdoll (una cápsula por hueso con peso; masas «sin ropa» de loco.py) sigue el clip con los motores implícitos de las
// juntas SwingTwist de Jolt. La única ayuda externa es una «mano invisible» PD en la raíz; su fuerza, dividida por el peso,
// es la fuerza residual. Suelo: el terreno del recorrido (cajas de Contraste y, en el irregular, una malla de Jolt).
// Novedad v2 (equilibrio desde Jolt, sustituye al ZMP cinemático del piloto):
//   · los puntos de contacto con el suelo salen del ContactListener de Jolt (polígono de apoyo real del ragdoll);
//   · el ZMP «pedido» se calcula con el movimiento simulado de TODOS los cuerpos (Newton–Euler multicuerpo, masas puntuales
//     en el CM de cada cápsula): si cae fuera del polígono de apoyo de Jolt, el suelo no puede dar ese momento y lo pone
//     la mano invisible → cuadro desequilibrado;
//   · control de cordura: el centro de presión REAL (lo pedido menos la mano) debe caer dentro del polígono.
// node fisica.ts <fisica_entrada.json> <salida.json>     (Jolt determinista: dt fijo, un hilo; se corre 2 veces y se compara)
import { readFileSync, writeFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import { createRequire } from 'node:module';
import { pathToFileURL, fileURLToPath } from 'node:url';
const CONTRASTE = process.env.CONTRASTE ?? fileURLToPath(new URL('../contraste', import.meta.url));
const { Escena, cargarJolt } = await import(pathToFileURL(CONTRASTE + '/src/escena.ts').href);
const M = await import(pathToFileURL(CONTRASTE + '/src/mate.ts').href);
const joltPath = createRequire(CONTRASTE + '/package.json').resolve('jolt-physics');
const J = await cargarJolt(() => import(pathToFileURL(joltPath).href).then((m: any) => m.default()));

type V = [number, number, number]; type Q = [number, number, number, number];
const [entrada, salida] = process.argv.slice(2);
const D = JSON.parse(readFileSync(entrada, 'utf8'));
const U = JSON.parse(readFileSync(new URL('./' + (process.env.BANCO_UMBRALES ?? 'umbrales.v2.json'), import.meta.url), 'utf8')).loco;
const FPS: number = D.fps, NT: number = D.cuerpos[0].p.length;
const DT = 1 / 240, G = 9.81;
const cuerpos = D.cuerpos as { id: string; padre: string | null; radio: number; media: number; masa: number; p: V[]; q: Q[] }[];
for (const c of cuerpos) c.q = c.q.map(q => { const n = Math.hypot(q[0], q[1], q[2], q[3]); return [q[0] / n, q[1] / n, q[2] / n, q[3] / n] as Q; });
const raiz: string = D.raiz;
const pies = new Set<string>(D.pies);
const RPIE = (D.cuerpos as { id: string; radio: number }[]).filter(c => D.pies.includes(c.id)).reduce((s, c, _, a) => s + c.radio / a.length, 0);

const qn = (q: Q): Q => M.qnorm(q);
function slerp(a: Q, b: Q, t: number): Q {
  let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  const bb: Q = d < 0 ? [-b[0], -b[1], -b[2], -b[3]] : b; d = Math.abs(d);
  if (d > 0.9995) return qn([a[0] + (bb[0] - a[0]) * t, a[1] + (bb[1] - a[1]) * t, a[2] + (bb[2] - a[2]) * t, a[3] + (bb[3] - a[3]) * t]);
  const th = Math.acos(d), s = Math.sin(th), wa = Math.sin((1 - t) * th) / s, wb = Math.sin(t * th) / s;
  return [a[0] * wa + bb[0] * wb, a[1] * wa + bb[1] * wb, a[2] * wa + bb[2] * wb, a[3] * wa + bb[3] * wb];
}
function logq(q: Q): V {
  const s = q[3] < 0 ? -1 : 1, x = q[0] * s, y = q[1] * s, z = q[2] * s, w = q[3] * s;
  const n = Math.hypot(x, y, z); if (n < 1e-9) return [2 * x, 2 * y, 2 * z];
  const a = 2 * Math.atan2(n, w); return [x / n * a, y / n * a, z / n * a];
}
function objetivo(c: (typeof cuerpos)[number], t: number) {
  const f = Math.min(t * FPS, NT - 1.0001), i = Math.floor(f), a = f - i;
  const p = M.add(c.p[i], M.scale(M.sub(c.p[i + 1], c.p[i]), a)) as V;
  const q = slerp(c.q[i], c.q[i + 1], a);
  const v = M.scale(M.sub(c.p[i + 1], c.p[i]), FPS) as V;
  const w = M.scale(logq(M.qmul(c.q[i + 1], M.qconj(c.q[i]))), FPS) as V;
  return { p, q, v, w };
}

// Inercia de la cápsula (cilindro de largo 2·media + radio): la del eje largo se acota a ≥ 50 % de la transversal. Una
// cápsula fina casi no tiene inercia alrededor de su eje y los motores la hacen girar sin fin (visto en el maniquí público).
function inerciaCapsula(c: { masa: number; radio: number; media: number }) {
  const L = 2 * (c.media + c.radio), r = c.radio;
  const t = c.masa * (3 * r * r + L * L) / 12, ax = Math.max(c.masa * r * r / 2, 0.5 * t);
  return { tipo: 'diagonal', d: [t, ax, t] as V };
}
function mecanismo() {
  const elementos: any[] = [];
  for (const [k, c] of (D.colision.cajas as { c: V; medias: V; q: Q }[]).entries())
    elementos.push({ clase: 'cuerpo', id: 'suelo' + k, movimiento: 'estatico', forma: { tipo: 'caja', medias: c.medias, radioConvexo: 0.01 },
      p: c.c, q: c.q, capa: 'suelo', friccion: 0.9 });
  for (const c of cuerpos) {
    const o = objetivo(c, 0);
    elementos.push({ clase: 'cuerpo', id: c.id, movimiento: 'dinamico', forma: { tipo: 'capsula', mediaAltura: c.media, radio: c.radio },
      p: o.p, q: o.q, capa: 'cuerpo', friccion: 0.9, masa: c.masa, inercia: inerciaCapsula(c), dormir: false, v0: o.v, w0: o.w,
      amortiguacion: { lineal: 0.0, angular: Number(process.env.FISICA_AMORT ?? 0) } });
  }
  for (const [k, j] of (D.juntas as { a: string; b: string; punto: V }[]).entries())
    elementos.push({ clase: 'junta', tipo: 'cono', id: 'j' + k, a: j.a, b: j.b, punto: j.punto, giro: [0, 1, 0], plano: [1, 0, 0],
      conoNormal: 0.99 * Math.PI, conoPlano: 0.99 * Math.PI, giroMin: -0.99 * Math.PI, giroMax: 0.99 * Math.PI });
  return { esquema: 1, nombre: 'ragdoll-banco', unidades: 'SI', angulos: 'rad', cuaternion: 'xyzw',
    mundo: { gravedad: [0, -G, 0], colision: { capas: [{ id: 'suelo', fase: 0 }, { id: 'cuerpo', fase: 1 }], fases: 2, chocan: [['suelo', 'cuerpo']] },
      maxCuerpos: 128, maxParesCuerpos: 4096, maxContactos: 4096, dormir: false },
    elementos, actuadores: [], sensores: [] };
}

const MODO = process.env.FISICA_MODO ?? U.fisica_motor_modo ?? 'rigidez';
const HZ = Number(process.env.FISICA_HZ ?? (MODO === 'frecuencia' ? U.fisica_motor_hz : U.fisica_rigidez_hz) ?? 50), PAR_MAX = 2000 * (D.masa_kg / 78);
const hijosDe = new Map<string, string[]>();
for (const c of cuerpos) if (c.padre) hijosDe.set(c.padre, [...(hijosDe.get(c.padre) ?? []), c.id]);
function inerciaSub(id: string, punto: V): number {
  let I = 0; const pila = [id];
  while (pila.length) {
    const b = porId.get(pila.pop()!)!; const d = M.len(M.sub(b.p[0], punto));
    I += b.masa * (d * d + 0.4 * b.radio * b.radio + (b.media * b.media) / 3);
    pila.push(...(hijosDe.get(b.id) ?? []));
  }
  return I;
}
const porId = new Map(cuerpos.map(c => [c.id, c]));
const MT = cuerpos.reduce((s, c) => s + c.masa, 0);
const com0 = M.scale(cuerpos.reduce((s, c) => M.add(s, M.scale(c.p[0], c.masa)), [0, 0, 0] as V), 1 / MT) as V;
const IT = cuerpos.reduce((s, b) => { const d = M.len(M.sub(b.p[0], com0)); return s + b.masa * (d * d + 0.4 * b.radio * b.radio + (b.media * b.media) / 3); }, 0);
const ALTO = Math.max(...cuerpos.map(c => c.p[0][1] + c.radio)) - Math.min(...cuerpos.map(c => c.p[0][1] - c.radio));
const wr = 2 * Math.PI * 2, KP = MT * wr * wr, KD = 2 * MT * wr, KPR = IT * wr * wr, KDR = 2 * IT * wr;

// casco convexo 2D (x, z) y distancia con signo (negativa dentro)
function casco(pts: [number, number][]): [number, number][] {
  const p = [...pts].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  if (p.length < 3) return p;
  const cr = (o: number[], a: number[], b: number[]) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lo: [number, number][] = [], up: [number, number][] = [];
  for (const q of p) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
  for (const q of p.reverse()) { while (up.length >= 2 && cr(up[up.length - 2], up[up.length - 1], q) <= 0) up.pop(); up.push(q); }
  return lo.slice(0, -1).concat(up.slice(0, -1));
}
function distCasco(p: [number, number], H: [number, number][]) {
  if (H.length === 0) return Infinity;
  if (H.length < 3) return Math.min(...H.map(h => Math.hypot(h[0] - p[0], h[1] - p[1])));
  let dentro = true, dmin = Infinity;
  for (let i = 0; i < H.length; i++) {
    const a = H[i], b = H[(i + 1) % H.length], e = [b[0] - a[0], b[1] - a[1]];
    if (e[0] * (p[1] - a[1]) - e[1] * (p[0] - a[0]) < 0) dentro = false;
    const t = Math.max(0, Math.min(1, ((p[0] - a[0]) * e[0] + (p[1] - a[1]) * e[1]) / Math.max(e[0] * e[0] + e[1] * e[1], 1e-12)));
    dmin = Math.min(dmin, Math.hypot(p[0] - (a[0] + t * e[0]), p[1] - (a[1] + t * e[1])));
  }
  return dentro ? -dmin : dmin;
}

function correr() {
  const e = new Escena(J, mecanismo() as any, { dt: DT, sub: 1, vel: Number(process.env.FISICA_VEL ?? 10), pos: Number(process.env.FISICA_POS ?? 2) });
  const { sistema, cuerpos: BI } = e.joltInterno;
  const sueloIdx = new Set<number>();
  for (const [id, b] of e.joltInterno.cuerpo) if (id.startsWith('suelo')) sueloIdx.add(b.GetID().GetIndex());
  // malla del terreno irregular (Contraste no la tiene: va directo a Jolt, estática, capa 'suelo' = 0)
  if (D.colision.malla) {
    const tl = new J.TriangleList(); const vv = D.colision.malla.v as V[];
    for (const t of D.colision.malla.t as number[][]) {
      const [a, b, c] = t.map(i => vv[i]);
      tl.push_back(new J.Triangle(new J.Vec3(a[0], a[1], a[2]), new J.Vec3(b[0], b[1], b[2]), new J.Vec3(c[0], c[1], c[2])));
    }
    const ms = new J.MeshShapeSettings(tl, new J.PhysicsMaterialList());
    const forma = ms.Create().Get();
    const bcs = new J.BodyCreationSettings(forma, new J.RVec3(0, 0, 0), new J.Quat(0, 0, 0, 1), J.EMotionType_Static, 0);
    bcs.mFriction = 0.9;
    const body = BI.CreateBody(bcs); BI.AddBody(body.GetID(), J.EActivation_DontActivate);
    sueloIdx.add(body.GetID().GetIndex());
  }
  const nombrePorIdx = new Map<number, string>();
  for (const [id, b] of e.joltInterno.cuerpo) nombrePorIdx.set(b.GetID().GetIndex(), id);
  // puntos de contacto con el suelo en este paso
  let contactos: { p: V; cuerpo: string }[] = [];
  const oyente = new J.ContactListenerJS();
  oyente.OnContactValidate = () => J.ValidateResult_AcceptAllContactsForThisBodyPair;
  const anotar = (b1p: number, b2p: number, mp: number) => {
    const b1 = J.wrapPointer(b1p, J.Body), b2 = J.wrapPointer(b2p, J.Body), m = J.wrapPointer(mp, J.ContactManifold);
    const i1 = b1.GetID().GetIndex(), i2 = b2.GetID().GetIndex();
    const s1 = sueloIdx.has(i1), s2 = sueloIdx.has(i2);
    if (s1 === s2) return;
    const otro = nombrePorIdx.get(s1 ? i2 : i1) ?? '?';
    const n = m.mRelativeContactPointsOn1.size();
    for (let k = 0; k < n; k++) { const q = m.GetWorldSpaceContactPointOn1(k); contactos.push({ p: [q.GetX(), q.GetY(), q.GetZ()], cuerpo: otro }); }
  };
  oyente.OnContactAdded = (a: number, b: number, m: number) => anotar(a, b, m);
  oyente.OnContactPersisted = (a: number, b: number, m: number) => anotar(a, b, m);
  oyente.OnContactRemoved = () => {};
  sistema.SetContactListener(oyente);

  const motores: { m: any; padre: string; hijo: string }[] = [];
  for (const [k, j] of (D.juntas as { a: string; b: string; punto: V }[]).entries()) {
    const m = J.castObject(e.joltInterno.junta.get('j' + k), J.SwingTwistConstraint);
    // v2: rigidez explícita por junta, escalada con la inercia de lo que cuelga de ella (subárbol) alrededor de la junta en
    // el cuadro 0: k = I·ω², c = 2·ζ·I·ω (ω = 2π·HZ_RIGIDEZ, ζ = 1). En v1 (modo frecuencia) Jolt usaba la masa efectiva de
    // la junta, que en columnas de cuerpos cortos y ligeros deja la junta blanda y el tronco se dobla aunque la pose sea fija.
    const I = inerciaSub(j.b, j.punto), w = 2 * Math.PI * HZ;
    for (const ms of [m.GetSwingMotorSettings(), m.GetTwistMotorSettings()]) {
      if (MODO === 'frecuencia') { ms.mSpringSettings.mFrequency = HZ; ms.mSpringSettings.mDamping = 1; }
      else { ms.mSpringSettings.mMode = J.ESpringMode_StiffnessAndDamping; ms.mSpringSettings.mStiffness = I * w * w; ms.mSpringSettings.mDamping = 2 * I * w; }
      ms.mMinTorqueLimit = -PAR_MAX; ms.mMaxTorqueLimit = PAR_MAX;
    }
    m.SetSwingMotorState(J.EMotorState_Position); m.SetTwistMotorState(J.EMotorState_Position);
    motores.push({ m, padre: j.a, hijo: j.b });
  }
  const qJ = new J.Quat(0, 0, 0, 1);
  let poseAnt: { p: V; q: Q } | null = null;
  let velF: { v: V; w: V } = { v: [0, 0, 0], w: [0, 0, 0] };
  const ALFA = DT * 30;
  const pasos = Math.floor((NT - 1) / FPS / DT);
  const F: number[] = [], Fy: number[] = [], Tq: number[] = [], err: number[] = [];
  const errC = new Map<string, number>();
  const VENT = 8;                                   // aceleraciones por diferencias de velocidad sobre 8 pasos (1/30 s)
  const hist: V[][] = [];
  const histMano: { f: V; tau: V }[] = [];
  const contVent: { p: V; cuerpo: string }[][] = [];
  let evaluados = 0, fueraZ = 0, copDentro = 0, copEval = 0, noPie = 0, conContacto = 0;
  const zmpFuera: number[] = [];
  let fPrev: V = [0, 0, 0], tPrev: V = [0, 0, 0];
  for (let k = 0; k < pasos; k++) {
    const t = k * DT;
    for (const mo of motores) {
      const qa = objetivo(porId.get(mo.padre)!, t).q, qb = objetivo(porId.get(mo.hijo)!, t).q;
      const r = M.qmul(M.qconj(qa), qb);
      qJ.Set(r[0], r[1], r[2], r[3]); mo.m.SetTargetOrientationBS(qJ);
    }
    // velocidad de la raíz por diferencias de su pose (no la velocidad interna de Jolt: con los pies apoyados, el
    // solucionador de velocidades y la corrección de posición pueden «pelear» y dar una velocidad que no es movimiento)
    const c = porId.get(raiz)!, o = objetivo(c, t), ps = e.pose(raiz);
    // y filtrada (media exponencial, constante de tiempo ~1/30 s): la mano invisible no responde al temblor del solucionador
    if (poseAnt) {
      const vb = M.scale(M.sub(ps.p, poseAnt.p), 1 / DT) as V, wb = M.scale(logq(M.qmul(ps.q as Q, M.qconj(poseAnt.q as Q))), 1 / DT) as V;
      velF = { v: M.add(M.scale(velF.v, 1 - ALFA), M.scale(vb, ALFA)) as V, w: M.add(M.scale(velF.w, 1 - ALFA), M.scale(wb, ALFA)) as V };
    } else velF = { v: o.v, w: o.w };
    const vel = velF;
    poseAnt = ps;
    const eR = logq(M.qmul(o.q, M.qconj(ps.q as Q)));
    const tau = M.add(M.scale(eR, KPR), M.scale(M.sub(o.w, vel.w), KDR)) as V;
    const f = M.add(M.scale(M.sub(o.p, ps.p), KP), M.scale(M.sub(o.v, vel.v), KD)) as V;
    e.aplicarCarga(raiz, { fuerza: f, par: tau, marco: 'mundo' });
    if (t >= 0.5) { F.push(M.len(f) / (MT * G)); Fy.push(f[1] / (MT * G)); Tq.push(M.len(tau) / (MT * G * ALTO)); }
    if (t >= 0.5 && k % 8 === 0) for (const b of cuerpos) { const d = M.len(M.sub(objetivo(b, t).p, e.pose(b.id).p)); err.push(d); errC.set(b.id, (errC.get(b.id) ?? 0) + d); }
    contactos = [];
    e.paso();
    // ---- equilibrio desde Jolt (después del paso: contactos y velocidades de este paso)
    const ps2 = cuerpos.map(b => e.pose(b.id).p as V);
    hist.push(ps2); if (hist.length > 2 * VENT + 1) hist.shift();
    histMano.push({ f, tau }); if (histMano.length > 2 * VENT) histMano.shift();
    contVent.push(contactos); if (contVent.length > 2 * VENT) contVent.shift();
    if (process.env.FISICA_DEBUG && k % 480 === 0) console.log('W', cuerpos.map(b => b.id + ':' + M.len(e.velocidad(b.id).w as V).toFixed(1)).join(' '));
    if (process.env.FISICA_DEBUG && k % 96 === 0) console.log('eR', eR.map(x => x.toFixed(3)), 'tau', tau.map(x => x.toFixed(0)), 'KPR', KPR.toFixed(0), 'IT', IT.toFixed(1));
    if (process.env.FISICA_DEBUG && k % 96 === 0) console.log('paso', k, 'contactos', contactos.length, 'raiz', (e.pose(raiz).p as number[]).map(x => x.toFixed(2)), 'obj', objetivo(porId.get(raiz)!, t).p.map(x => x.toFixed(2)), 'mano', f.map(x => (x / (MT * G)).toFixed(2)));
    if (t >= 0.5 && hist.length === 2 * VENT + 1 && k % 8 === 0) {
      // contactos de toda la ventana (la misma de las aceleraciones): el apoyo de esos 1/30 s
      const pts = contVent.flat().map(x => x.p);
      if (pts.length) {
        conContacto++;
        if (contVent.flat().some(x => !pies.has(x.cuerpo))) noPie++;
        const h0 = pts.reduce((s, p) => s + p[1], 0) / pts.length;
        const H = casco(pts.map(p => [p[0], p[2]] as [number, number]));
        // fuerza y momento pedidos (alrededor de O = (0, h0, 0)), masas puntuales en el CM de cada cápsula
        let Fx = 0, Fyy = 0, Fz = 0, Mx = 0, Mz = 0;
        cuerpos.forEach((b, i) => {
          // aceleración por segunda diferencia de posiciones (centrada en el paso k − VENT)
          const a = M.scale(M.add(M.sub(hist[2 * VENT][i], M.scale(hist[VENT][i], 2)), hist[0][i]), 1 / ((VENT * DT) ** 2)) as V;
          const fx = b.masa * a[0], fy = b.masa * (a[1] + G), fz = b.masa * a[2];
          const p = hist[VENT][i], ry = p[1] - h0;
          Fx += fx; Fyy += fy; Fz += fz;
          Mx += ry * fz - p[2] * fy; Mz += p[0] * fy - ry * fx;
        });
        if (process.env.FISICA_DEBUG && k % 48 === 0) console.log(t.toFixed(2), 'Fyy', (Fyy / (MT * G)).toFixed(2), 'mano', f.map(x => (x / (MT * G)).toFixed(2)), 'raiz obj', o.p.map(x => x.toFixed(2)), 'real', (ps.p as number[]).map(x => x.toFixed(2)), 'h0', h0.toFixed(3), 'n', pts.length, [...new Set(contactos.map(x => x.cuerpo))].join(','));
        if (Fyy > 0.3 * MT * G) {
          evaluados++;
          const zmp: [number, number] = [Mz / Fyy, -Mx / Fyy];
          // el pie es una cápsula: su apoyo real tiene el ancho de la cápsula (radio medio de los pies)
          const d = distCasco(zmp, H) - RPIE;
          zmpFuera.push(d);
          if (d > U.cop_margen_m) fueraZ++;
          // centro de presión real: lo pedido menos la mano (fuerza f y par tau aplicados en la raíz en este paso)
          const pr = hist[VENT][cuerpos.findIndex(b => b.id === raiz)], ry = pr[1] - h0;
          const fm = M.scale(histMano.reduce((s2, x) => M.add(s2, x.f), [0, 0, 0] as V), 1 / histMano.length) as V;
          const tm = M.scale(histMano.reduce((s2, x) => M.add(s2, x.tau), [0, 0, 0] as V), 1 / histMano.length) as V;
          const Fy2 = Fyy - fm[1];
          if (Fy2 > 0.3 * MT * G) {
            const Mx2 = Mx - (ry * fm[2] - pr[2] * fm[1]) - tm[0], Mz2 = Mz - (pr[0] * fm[1] - ry * fm[0]) - tm[2];
            copEval++;
            if (distCasco([Mz2 / Fy2, -Mx2 / Fy2], H) - RPIE <= U.cop_margen_m) copDentro++;
            if (process.env.FISICA_DEBUG && k % 240 === 0) console.log(t.toFixed(2), 'Fy', (Fyy / (MT * G)).toFixed(2), 'Fy2', (Fy2 / (MT * G)).toFixed(2), 'zmp', zmp.map(x => x.toFixed(2)), 'cop', [Mz2 / Fy2, -Mx2 / Fy2].map(x => x.toFixed(2)), 'casco', JSON.stringify(H.map(h => h.map(x => +x.toFixed(2)))), 'raiz', (pr as number[]).map(x => x.toFixed(2)), 'n', pts.length, [...new Set(contactos.map(x => x.cuerpo))].join(','));
          }
        }
      }
    }
    fPrev = f; tPrev = tau;
  }
  void fPrev; void tPrev;
  e.destruir();
  const h = createHash('sha256').update(new Float64Array(F)).digest('hex');
  const nE = err.length / cuerpos.length;
  const errPorCuerpo = Object.fromEntries([...errC].map(([k, v]) => [k, +(100 * v / nE).toFixed(1)]));
  return { errPorCuerpo, F, Fy, Tq, err, h, evaluados, fueraZ, copDentro, copEval, noPie, conContacto, zmpFuera };
}
const pct = (a: number[], p: number) => { const s = [...a].sort((x, y) => x - y); return s[Math.min(s.length - 1, Math.floor(p / 100 * s.length))]; };
const media = (a: number[]) => a.reduce((s, x) => s + x, 0) / Math.max(a.length, 1);
const t0 = Date.now();
const r1 = correr(), r2 = correr();
const out: any = {
  residual_media_peso: media(r1.F), residual_p95_peso: pct(r1.F, 95), residual_vertical_media_peso: media(r1.Fy),
  par_mano_media: media(r1.Tq), par_mano_p95: pct(r1.Tq, 95), error_seguimiento_media_cm: 100 * media(r1.err), error_seguimiento_p95_cm: 100 * pct(r1.err, 95),
  equilibrio: { zmp_jolt_fuera_pct: 100 * r1.fueraZ / Math.max(r1.evaluados, 1), cuadros_evaluados: r1.evaluados,
    zmp_distancia_mediana_cm: 100 * (r1.zmpFuera.length ? pct(r1.zmpFuera, 50) : NaN),
    cop_real_dentro_pct: 100 * r1.copDentro / Math.max(r1.copEval, 1), contacto_no_pie_pct: 100 * r1.noPie / Math.max(r1.conContacto, 1),
    nota: 'ZMP pedido por el movimiento simulado (multicuerpo, masas puntuales) frente al polígono de contactos de Jolt; cop_real_dentro_pct es el control de cordura' },
  error_por_cuerpo_cm: r1.errPorCuerpo, masa_kg: MT, pasos: r1.F.length, hash1: r1.h, hash2: r2.h, determinista: r1.h === r2.h, segundos: (Date.now() - t0) / 1000,
  suelo: D.suelo, motor: 'jolt-physics 1.1.1 (WASM) vía Contraste', dt: DT,
  ganancias: { motores_modo: MODO, motores_hz: HZ, par_max_nm: PAR_MAX, mano_hz: 2, zeta: 1, juntas: 'SwingTwist de Jolt con motores de posición' },
};
out.banderas = {
  residual: U.residual_max_peso == null ? null : out.residual_media_peso > U.residual_max_peso,
  equilibrio: U.equilibrio_fuera_max_pct == null ? null : out.equilibrio.zmp_jolt_fuera_pct > U.equilibrio_fuera_max_pct,
};
writeFileSync(salida, JSON.stringify(out, null, 1));
console.log('FISICA OK', salida, JSON.stringify({ res: +out.residual_media_peso.toFixed(3), par: +out.par_mano_media.toFixed(3), zmp: +out.equilibrio.zmp_jolt_fuera_pct.toFixed(1),
  cop: +out.equilibrio.cop_real_dentro_pct.toFixed(1), nopie: +out.equilibrio.contacto_no_pie_pct.toFixed(1), err_cm: +out.error_seguimiento_media_cm.toFixed(1), det: out.determinista }));
