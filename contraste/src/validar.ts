// Validación en ejecución de una descripción (`Mecanismo`) y de un `Solver`. Rechaza con un error que dice dónde está
// el fallo: esquema desconocido, ids repetidos, referencias inexistentes o a algo creado después, ejes degenerados,
// masas o tensores inválidos, valores no finitos. No corrige nada.
import type { Mecanismo, Solver, Elemento, Cuerpo } from './tipos.ts';
import { VERSION_ESQUEMA } from './tipos.ts';
import { type V, type M3, dot, len } from './mate.ts';

export class DescripcionInvalida extends Error {}

/** Tolerancias. Los ejes del caso salen de cuaterniones del MJCF que no son exactamente unitarios (|q|² ≈ 1 − 5e-7). */
export const TOL = { unidad: 1e-5, perpendicular: 1e-5, simetria: 1e-9 };

const mal = (donde: string, que: string): never => { throw new DescripcionInvalida(`${donde}: ${que}`); };

function finitos(x: unknown, donde: string): void {
    if (typeof x === 'number') { if (!Number.isFinite(x)) mal(donde, `valor no finito (${x})`); }
    else if (Array.isArray(x)) x.forEach((y, i) => finitos(y, `${donde}[${i}]`));
    else if (x && typeof x === 'object') for (const [k, y] of Object.entries(x)) finitos(y, `${donde}.${k}`);
}
const vec = (v: unknown, n: number, donde: string) => {
    if (!Array.isArray(v) || v.length !== n || !v.every(x => typeof x === 'number')) mal(donde, `se esperaba un vector de ${n} números`);
};
const unitario = (v: V, donde: string) => { if (Math.abs(len(v) - 1) > TOL.unidad) mal(donde, `eje no unitario (|e| = ${len(v)})`); };
const positivo = (x: unknown, donde: string) => { if (typeof x !== 'number' || !(x > 0)) mal(donde, `debe ser > 0 (${x})`); };
const noNegativo = (x: unknown, donde: string) => { if (typeof x !== 'number' || !(x >= 0)) mal(donde, `debe ser ≥ 0 (${x})`); };

/** Simétrico (con tolerancia relativa: R·diag·Rᵀ no sale simétrico bit a bit) y definido positivo (menores principales). */
function tensor(m: M3, donde: string) {
    if (!Array.isArray(m) || m.length !== 3) mal(donde, 'se esperaba una matriz 3×3'); m.forEach((r, i) => vec(r, 3, `${donde}[${i}]`));
    const escala = Math.max(...m.flat().map(Math.abs));
    for (let i = 0; i < 3; i++) for (let j = i + 1; j < 3; j++)
        if (Math.abs(m[i][j] - m[j][i]) > TOL.simetria * escala) mal(donde, `tensor no simétrico en (${i},${j})`);
    const m1 = m[0][0], m2 = m[0][0] * m[1][1] - m[0][1] * m[1][0];
    const m3 = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if (!(m1 > 0 && m2 > 0 && m3 > 0)) mal(donde, 'tensor no definido positivo');
}

function cuerpo(c: Cuerpo, donde: string, m: Mecanismo) {
    if (c.movimiento !== 'estatico' && c.movimiento !== 'dinamico') mal(donde, `movimiento desconocido (${c.movimiento})`);
    vec(c.p, 3, `${donde}.p`); vec(c.q, 4, `${donde}.q`);
    if (Math.abs(Math.hypot(...c.q) - 1) > 1e-6) mal(`${donde}.q`, `cuaternión no unitario (|q| = ${Math.hypot(...c.q)}); orden x, y, z, w`);
    const f = c.forma;
    if (f?.tipo === 'esfera') positivo(f.radio, `${donde}.forma.radio`);
    else if (f?.tipo === 'caja') { vec(f.medias, 3, `${donde}.forma.medias`); f.medias.forEach((x, i) => positivo(x, `${donde}.forma.medias[${i}]`)); noNegativo(f.radioConvexo, `${donde}.forma.radioConvexo`); }
    else if (f?.tipo === 'capsula') { positivo(f.mediaAltura, `${donde}.forma.mediaAltura`); positivo(f.radio, `${donde}.forma.radio`); }
    else mal(`${donde}.forma`, 'forma desconocida');
    const col = m.mundo.colision;
    if (col === 'ninguna') { if (c.capa !== undefined) mal(`${donde}.capa`, 'con colision "ninguna" no hay capas'); }
    else if (c.capa === undefined || !col.capas.some(k => k.id === c.capa)) mal(`${donde}.capa`, `capa "${c.capa}" inexistente`);
    if (c.friccion !== undefined) noNegativo(c.friccion, `${donde}.friccion`);
    if (c.restitucion !== undefined && !(c.restitucion >= 0 && c.restitucion <= 1)) mal(`${donde}.restitucion`, 'entre 0 y 1');
    if (c.grupo) {
        const t = m.mundo.gruposFiltro?.find(g => g.id === c.grupo!.tabla);
        if (!t) mal(`${donde}.grupo.tabla`, `tabla de grupos "${c.grupo.tabla}" inexistente`);
        else if (!Number.isInteger(c.grupo.subgrupo) || c.grupo.subgrupo < 0 || c.grupo.subgrupo >= t.subgrupos) mal(`${donde}.grupo.subgrupo`, `fuera de 0…${t.subgrupos - 1}`);
        if (!Number.isInteger(c.grupo.grupo) || c.grupo.grupo < 0) mal(`${donde}.grupo.grupo`, 'entero ≥ 0');
    }
    if (c.activar !== undefined && typeof c.activar !== 'boolean') mal(`${donde}.activar`, 'booleano');
    if (c.movimiento === 'estatico') {
        if (c.v0 || c.w0 || c.calidad || c.factorGravedad !== undefined) mal(donde, 'un cuerpo estático no lleva velocidad, calidad ni factor de gravedad');
        if (c.masa !== undefined || c.inercia !== undefined) mal(donde, 'un cuerpo estático no lleva masa ni inercia');
        return;
    }
    positivo(c.masa, `${donde}.masa`);
    const I = c.inercia;
    if (!I) mal(`${donde}.inercia`, 'falta (diagonal, tensor o desdeForma)');
    else if (I.tipo === 'diagonal') { vec(I.d, 3, `${donde}.inercia.d`); I.d.forEach((x, i) => positivo(x, `${donde}.inercia.d[${i}]`)); }
    else if (I.tipo === 'tensor') tensor(I.m, `${donde}.inercia.m`);
    else if (I.tipo !== 'desdeForma') mal(`${donde}.inercia`, 'tipo desconocido');
    if (c.amortiguacion) for (const k of ['lineal', 'angular'] as const) if (c.amortiguacion[k] !== undefined) noNegativo(c.amortiguacion[k], `${donde}.amortiguacion.${k}`);
    if (c.velocidadMax) for (const k of ['lineal', 'angular'] as const) if (c.velocidadMax[k] !== undefined) positivo(c.velocidadMax[k], `${donde}.velocidadMax.${k}`);
    if (c.calidad !== undefined && c.calidad !== 'discreta' && c.calidad !== 'lineal') mal(`${donde}.calidad`, 'discreta o lineal');
    if (c.v0) vec(c.v0, 3, `${donde}.v0`); if (c.w0) vec(c.w0, 3, `${donde}.w0`);
}

function colision(m: Mecanismo) {
    const col = m.mundo.colision;
    if (col !== 'ninguna') {
        if (!col || !Array.isArray(col.capas) || !col.capas.length) mal('mundo.colision', 'se esperaba "ninguna" o { capas, fases, chocan }');
        if (!Number.isInteger(col.fases) || col.fases < 1) mal('mundo.colision.fases', 'entero ≥ 1');
        const ids = new Set<string>();
        col.capas.forEach((c, i) => {
            if (!c.id || ids.has(c.id)) mal(`mundo.colision.capas[${i}]`, `id vacío o repetido "${c.id}"`); ids.add(c.id);
            if (!Number.isInteger(c.fase) || c.fase < 0 || c.fase >= col.fases) mal(`mundo.colision.capas[${i}].fase`, `fuera de 0…${col.fases - 1}`);
        });
        col.chocan.forEach(([a, b], i) => { if (!ids.has(a) || !ids.has(b)) mal(`mundo.colision.chocan[${i}]`, `capa inexistente (${a}, ${b})`); });
    }
    const tablas = new Set<string>();
    (m.mundo.gruposFiltro ?? []).forEach((g, i) => {
        const donde = `mundo.gruposFiltro[${i}] (${g.id})`;
        if (!g.id || tablas.has(g.id)) mal(donde, 'id vacío o repetido'); tablas.add(g.id);
        if (!Number.isInteger(g.subgrupos) || g.subgrupos < 1) mal(`${donde}.subgrupos`, 'entero ≥ 1');
        g.excluir.forEach(([a, b], k) => {
            for (const x of [a, b]) if (!Number.isInteger(x) || x < 0 || x >= g.subgrupos) mal(`${donde}.excluir[${k}]`, `subgrupo ${x} fuera de 0…${g.subgrupos - 1}`);
        });
    });
}

export function validarMecanismo(m: Mecanismo): void {
    if (!m || typeof m !== 'object') mal('mecanismo', 'no es un objeto');
    if (m.esquema !== VERSION_ESQUEMA) mal('esquema', `versión ${m.esquema} desconocida (se admite ${VERSION_ESQUEMA})`);
    if (m.unidades !== 'SI' || m.angulos !== 'rad' || m.cuaternion !== 'xyzw') mal('convenciones', 'se exige unidades SI, ángulos en rad y cuaternión xyzw');
    finitos(m, 'mecanismo');
    vec(m.mundo?.gravedad, 3, 'mundo.gravedad');
    colision(m);
    for (const k of ['maxCuerpos', 'maxParesCuerpos', 'maxContactos'] as const)
        if (!Number.isInteger(m.mundo[k]) || m.mundo[k] < 1) mal(`mundo.${k}`, 'entero ≥ 1');
    if (!Array.isArray(m.elementos) || !Array.isArray(m.actuadores) || !Array.isArray(m.sensores)) mal('mecanismo', 'elementos, actuadores y sensores son listas');

    const cuerpos = new Map<string, Cuerpo>(), juntas = new Map<string, Elemento & { clase: 'junta' }>(), ids = new Set<string>();
    const nuevo = (id: unknown, donde: string) => {
        if (typeof id !== 'string' || !id) mal(donde, 'id vacío');
        if (ids.has(id as string)) mal(donde, `id repetido "${id}"`); ids.add(id as string);
    };
    const refCuerpo = (id: string, donde: string) => { if (!cuerpos.has(id)) mal(donde, `cuerpo "${id}" inexistente o declarado después`); return cuerpos.get(id)!; };
    m.elementos.forEach((e, i) => {
        const donde = `elementos[${i}] (${(e as { id?: string }).id})`;
        nuevo(e.id, donde);
        if (e.clase === 'cuerpo') { cuerpo(e, donde, m); cuerpos.set(e.id, e); return; }
        if (e.clase !== 'junta') mal(donde, 'clase desconocida');
        const a = refCuerpo(e.a, `${donde}.a`), b = refCuerpo(e.b, `${donde}.b`);
        if (e.a === e.b) mal(donde, 'una junta une dos cuerpos distintos');
        if (a.movimiento === 'estatico' && b.movimiento === 'estatico') mal(donde, 'une dos cuerpos estáticos');
        if (e.tipo === 'bisagra') {
            vec(e.punto, 3, `${donde}.punto`); unitario(e.eje, `${donde}.eje`); unitario(e.normal, `${donde}.normal`);
            if (Math.abs(dot(e.eje, e.normal)) > TOL.perpendicular) mal(donde, 'eje y normal no son perpendiculares');
            if (e.limite && !(e.limite[0] <= e.limite[1])) mal(`${donde}.limite`, 'min > max');
            if (e.limite && (e.limite[0] < -Math.PI || e.limite[1] > Math.PI)) mal(`${donde}.limite`, 'fuera de [−π, π] (¿grados en vez de radianes?)');
        } else if (e.tipo === 'distancia') {
            vec(e.puntoA, 3, `${donde}.puntoA`); vec(e.puntoB, 3, `${donde}.puntoB`); noNegativo(e.min, `${donde}.min`);
            if (!(e.min <= e.max)) mal(donde, 'min > max');
        } else if (e.tipo === 'rotula') vec(e.punto, 3, `${donde}.punto`);
        else if (e.tipo === 'seisgdl') {
            vec(e.punto, 3, `${donde}.punto`); unitario(e.ejeX, `${donde}.ejeX`); unitario(e.ejeY, `${donde}.ejeY`);
            if (Math.abs(dot(e.ejeX, e.ejeY)) > TOL.perpendicular) mal(donde, 'ejeX y ejeY no son perpendiculares');
            const ok = ['TX', 'TY', 'TZ', 'RX', 'RY', 'RZ'];
            e.fijos.forEach(f => { if (!ok.includes(f)) mal(`${donde}.fijos`, `eje desconocido ${f}`); });
            if (new Set(e.fijos).size !== e.fijos.length) mal(`${donde}.fijos`, 'eje repetido');
            if (e.columpio !== undefined && e.columpio !== 'cono' && e.columpio !== 'piramide') mal(`${donde}.columpio`, 'cono o piramide');
            (e.limitados ?? []).forEach((l, k) => {
                if (!ok.includes(l.eje)) mal(`${donde}.limitados[${k}]`, `eje desconocido ${l.eje}`);
                if (e.fijos.includes(l.eje)) mal(`${donde}.limitados[${k}]`, `el eje ${l.eje} ya es fijo`);
                if (!(l.min <= l.max)) mal(`${donde}.limitados[${k}]`, 'min > max');
                if (l.eje[0] === 'R' && (l.min < -Math.PI || l.max > Math.PI)) mal(`${donde}.limitados[${k}]`, 'giro fuera de [−π, π] (¿grados en vez de radianes?)');
            });
        } else if (e.tipo === 'cono') {
            vec(e.punto, 3, `${donde}.punto`); unitario(e.giro, `${donde}.giro`); unitario(e.plano, `${donde}.plano`);
            if (Math.abs(dot(e.giro, e.plano)) > TOL.perpendicular) mal(donde, 'giro y plano no son perpendiculares');
            for (const k of ['conoNormal', 'conoPlano'] as const) if (!(e[k] >= 0 && e[k] <= Math.PI)) mal(`${donde}.${k}`, 'semiángulo fuera de [0, π] (¿grados en vez de radianes?)');
            if (!(e.giroMin <= e.giroMax) || e.giroMin < -Math.PI || e.giroMax > Math.PI) mal(donde, 'rango de giro inválido (min ≤ max, dentro de [−π, π])');
        } else mal(donde, `tipo de junta desconocido (${(e as { tipo: string }).tipo})`);
        juntas.set(e.id, e);
    });
    const actuadas = new Set<string>();
    m.actuadores.forEach((a, i) => {
        const donde = `actuadores[${i}] (${a.id})`;
        nuevo(a.id, donde);
        const j = juntas.get(a.junta);
        if (!j) mal(`${donde}.junta`, `junta "${a.junta}" inexistente`);
        else if (j.tipo !== 'bisagra') mal(`${donde}.junta`, 'solo se actúan bisagras');
        if (actuadas.has(a.junta)) mal(donde, 'dos actuadores en la misma junta'); actuadas.add(a.junta);
        if (a.modo !== 'posicion') mal(`${donde}.modo`, 'solo "posicion" en esta versión');
        noNegativo(a.rigidez, `${donde}.rigidez`); noNegativo(a.amortiguacion, `${donde}.amortiguacion`); positivo(a.parMax, `${donde}.parMax`);
    });
    const actuadores = new Set(m.actuadores.map(a => a.id));
    const extremo = (x: { cuerpo?: string; mundo?: V; local?: V }, donde: string) => {
        if ('mundo' in x && x.mundo) vec(x.mundo, 3, `${donde}.mundo`);
        else { refCuerpo(x.cuerpo as string, `${donde}.cuerpo`); if (x.local) vec(x.local, 3, `${donde}.local`); }
    };
    m.sensores.forEach((s, i) => {
        const donde = `sensores[${i}] (${s.id})`;
        nuevo(s.id, donde);
        if (s.tipo === 'residuoLongitud') { extremo(s.a, `${donde}.a`); extremo(s.b, `${donde}.b`); vec(s.a.local, 3, `${donde}.a.local`); vec(s.b.local, 3, `${donde}.b.local`); positivo(s.largo, `${donde}.largo`); }
        else if (s.tipo === 'deriva') { if (!s.pares.length) mal(donde, 'sin pares'); s.pares.forEach((p, k) => { extremo(p.a, `${donde}.pares[${k}].a`); extremo(p.b, `${donde}.pares[${k}].b`); }); }
        else if (s.tipo === 'anguloBisagra') { if (juntas.get(s.junta)?.tipo !== 'bisagra') mal(donde, `bisagra "${s.junta}" inexistente`); }
        else if (s.tipo === 'separacionAnclas') { if (juntas.get(s.junta)?.tipo !== 'rotula') mal(donde, `rótula "${s.junta}" inexistente`); }
        else if (s.tipo === 'impulsoSobreSubpaso') { const t = juntas.get(s.junta)?.tipo; if (t !== 'distancia' && t !== 'rotula') mal(donde, `junta de distancia o rótula "${s.junta}" inexistente`); }
        else if (s.tipo === 'impulsoMotorSobreSubpaso') { if (!actuadores.has(s.actuador)) mal(donde, `actuador "${s.actuador}" inexistente`); }
        else mal(donde, `tipo de sensor desconocido (${(s as { tipo: string }).tipo})`);
    });
}

export function validarSolver(s: Solver): void {
    finitos(s, 'solver');
    positivo(s.dt, 'solver.dt');
    for (const k of ['sub', 'vel'] as const) if (!Number.isInteger(s[k]) || s[k] < 1) mal(`solver.${k}`, 'entero ≥ 1');
    if (!Number.isInteger(s.pos) || s.pos < 0) mal('solver.pos', 'entero ≥ 0');
    if (s.baumgarte !== undefined && !(s.baumgarte >= 0 && s.baumgarte <= 1)) mal('solver.baumgarte', 'entre 0 y 1');
}
