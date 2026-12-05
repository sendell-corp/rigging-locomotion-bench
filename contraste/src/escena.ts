// Mecanismo (datos) → escena de Jolt, y la API para moverla y medirla.
//
// La creación reproduce llamada a llamada la de los dos orígenes (pushrod-ankle-jolt `Ankle` y anatomical-ragdoll-jolt
// `BowlingScene`): mismo arranque del mundo, mismas llamadas por cuerpo y por junta, en el orden de `elementos`, y los
// motores al final en el orden de `actuadores`. Por defecto los temporales de Jolt (Vec3, RVec3, Quat, CollisionGroup…)
// se crean y NO se liberan, igual que en los orígenes. Con `liberarTemporales` (opción, o CONTRASTE_LIBERAR=1 en el
// entorno) se destruyen tras cada llamada que los copia; ver ESTADO.md para lo que eso cambia (medido).
//
// Operaciones y lo que tocan:
//   paso()            Step(dt, sub) y t += dt. Las cargas de aplicarCarga se consumen en este paso.
//   objetivos(lote)   ángulo objetivo de los actuadores dados (rad). No toca el reloj ni el estado.
//   poner(estados)    teletransporte parcial: p, q, v, w de los cuerpos dados (SetPositionRotationAndVelocity), en el
//                     orden dado. NO toca el reloj, los objetivos ni las cachés del solucionador (los impulsos
//                     acumulados para el arranque en caliente siguen ahí): es lo que hacía `reset()` en el origen.
//   estado()          p, q, v, w de todos los cuerpos dinámicos, en orden de creación. No incluye cachés internas.
//   leer(sensor)      una lectura con unidad, marco, ventana y estado; un fallo es estado 'no-finito' y valor null.
//   joltInterno       los objetos de Jolt, para lo que esta API no cubre (no es interfaz estable).
import type Jolt from 'jolt-physics';
import type { Mecanismo, Solver, Cuerpo, Junta, Actuador, Sensor, EstadoCuerpo, Lectura, Carga, Extremo, Forma } from './tipos.ts';
import { validarMecanismo, validarSolver, DescripcionInvalida } from './validar.ts';
import { type V, type Q, add, sub, len, qrot, qconj } from './mate.ts';

export type J = typeof Jolt;

let promesaJolt: Promise<J> | null = null;
/** Carga única del WASM (como `loadJolt` del origen). En Node: cargarJolt(() => import('jolt-physics').then(m => m.default())). */
export function cargarJolt(init: () => Promise<J>): Promise<J> { return promesaJolt ??= init(); }

/** Pose de un cuerpo de Jolt (igual que `pose()` del origen). */
export function pose(b: Jolt.Body): { p: V; q: Q } {
    const p = b.GetPosition(), q = b.GetRotation();
    return { p: [p.GetX(), p.GetY(), p.GetZ()], q: [q.GetX(), q.GetY(), q.GetZ(), q.GetW()] };
}
const v3 = (v: Jolt.Vec3): V => [v.GetX(), v.GetY(), v.GetZ()];

export interface JoltInterno {
    J: J; interfaz: Jolt.JoltInterface; sistema: Jolt.PhysicsSystem; cuerpos: Jolt.BodyInterface;
    cuerpo: Map<string, Jolt.Body>; junta: Map<string, Jolt.Constraint>;
}

export interface OpcionesEscena { liberarTemporales?: boolean }
const LIBERAR_POR_DEFECTO = (globalThis as { process?: { env?: Record<string, string | undefined> } }).process?.env?.CONTRASTE_LIBERAR === '1';

/** Mundo de Jolt (tobillo sim.ts:74–87, ragdoll sim.ts:67–78, mismo orden). 'ninguna' = una capa en la que nada choca. */
function crearMundo(J: J, m: Mecanismo, opt: Solver, tmp: <T>(x: T) => T) {
    const s = new J.JoltSettings(); s.mMaxBodies = m.mundo.maxCuerpos; s.mMaxBodyPairs = m.mundo.maxParesCuerpos; s.mMaxContactConstraints = m.mundo.maxContactos;
    const col = m.mundo.colision === 'ninguna' ? { capas: [{ id: '', fase: 0 }], fases: 1, chocan: [] as [string, string][] } : m.mundo.colision;
    const n = col.capas.length, idx = (id: string) => col.capas.findIndex(c => c.id === id);
    const olf = new J.ObjectLayerPairFilterTable(n);
    for (const [a, b] of col.chocan) olf.EnableCollision(idx(a), idx(b));
    const bpi = new J.BroadPhaseLayerInterfaceTable(n, col.fases);
    col.capas.forEach((c, i) => bpi.MapObjectToBroadPhaseLayer(i, tmp(new J.BroadPhaseLayer(c.fase))));
    s.mObjectLayerPairFilter = olf; s.mBroadPhaseLayerInterface = bpi;
    s.mObjectVsBroadPhaseLayerFilter = new J.ObjectVsBroadPhaseLayerFilterTable(bpi, col.fases, olf, n);
    const interfaz = new J.JoltInterface(s); J.destroy(s);
    const sistema = interfaz.GetPhysicsSystem(), cuerpos = sistema.GetBodyInterface();
    const ps = sistema.GetPhysicsSettings();
    ps.mNumVelocitySteps = opt.vel; ps.mNumPositionSteps = opt.pos;
    if (opt.baumgarte !== undefined) ps.mBaumgarte = opt.baumgarte;
    if (opt.warmStart !== undefined) ps.mConstraintWarmStart = opt.warmStart;
    if (m.mundo.dormir !== undefined) ps.mAllowSleeping = m.mundo.dormir;
    sistema.SetPhysicsSettings(ps);
    sistema.SetGravity(tmp(new J.Vec3(...m.mundo.gravedad)));
    // tablas de grupos (refcontadas por Jolt: las retienen los CollisionGroup de los cuerpos)
    const grupos = new Map<string, Jolt.GroupFilterTable>();
    for (const g of m.mundo.gruposFiltro ?? []) {
        const t = new J.GroupFilterTable(g.subgrupos);
        for (const [a, b] of g.excluir) t.DisableCollision(a, b);
        grupos.set(g.id, t);
    }
    return { interfaz, sistema, cuerpos, grupos, capa: (id?: string) => id === undefined ? 0 : idx(id) };
}

export class Escena {
    readonly mecanismo: Mecanismo; readonly solver: Readonly<Solver>;
    readonly joltInterno: JoltInterno;
    /** Reloj de la escena (s): suma de dt por paso, como `time` del origen. */
    t = 0;
    private sensores = new Map<string, Sensor>();
    private actuadores = new Map<string, Actuador>();
    private dinamicos: string[] = [];
    private anclasRotula = new Map<string, { a: V; b: V }>();   // anclas locales de cada rótula (pose de creación)
    private grupos: Map<string, Jolt.GroupFilterTable>; private capa: (id?: string) => number;
    private liberarTemporales: boolean; private pendientes: { destroy?: unknown }[] = [];
    /** Registra un temporal creado con `new` (nunca algo que devuelve Jolt) para liberarlo si la opción está activa. */
    private tmp = <T>(x: T): T => { if (this.liberarTemporales) this.pendientes.push(x as { destroy?: unknown }); return x; };
    private liberar() { if (this.pendientes.length) { for (const x of this.pendientes) this.joltInterno.J.destroy(x as never); this.pendientes = []; } }

    constructor(J: J, m: Mecanismo, opt: Solver, op: OpcionesEscena = {}) {
        validarMecanismo(m); validarSolver(opt);
        this.mecanismo = m; this.solver = { ...opt };
        this.liberarTemporales = op.liberarTemporales ?? LIBERAR_POR_DEFECTO;
        const { interfaz, sistema, cuerpos, grupos, capa } = crearMundo(J, m, opt, this.tmp);
        this.joltInterno = { J, interfaz, sistema, cuerpos, cuerpo: new Map(), junta: new Map() };
        this.grupos = grupos; this.capa = capa; this.liberar();
        const poses = new Map<string, { p: V; q: Q }>();
        for (const e of m.elementos) {
            if (e.clase === 'cuerpo') { this.joltInterno.cuerpo.set(e.id, this.crearCuerpo(e)); this.liberar(); poses.set(e.id, { p: e.p, q: e.q }); if (e.movimiento === 'dinamico') this.dinamicos.push(e.id); }
            else {
                this.joltInterno.junta.set(e.id, this.crearJunta(e)); this.liberar();
                if (e.tipo === 'rotula') {
                    const local = (c: { p: V; q: Q }) => qrot(qconj(c.q), sub(e.punto, c.p));
                    this.anclasRotula.set(e.id, { a: local(poses.get(e.a)!), b: local(poses.get(e.b)!) });
                }
            }
        }
        for (const a of m.actuadores) { this.configurarMotor(a); this.actuadores.set(a.id, a); }
        this.liberar();
        for (const s of m.sensores) this.sensores.set(s.id, s);
    }

    private forma(f: Forma): Jolt.Shape {
        const J = this.joltInterno.J;
        if (f.tipo === 'esfera') return new J.SphereShape(f.radio);
        if (f.tipo === 'caja') return new J.BoxShape(this.tmp(new J.Vec3(f.medias[0], f.medias[1], f.medias[2])), f.radioConvexo);
        return new J.CapsuleShape(f.mediaAltura, f.radio);
    }

    /** Como `body()` del tobillo (sim.ts:91–109) y los cuerpos del ragdoll (sim.ts:87–131, 206–214): masa e inercia
     *  dadas (diagonal o tensor) o calculadas de la forma; capa, fricción, grupo, velocidad inicial y activación. */
    private crearCuerpo(c: Cuerpo): Jolt.Body {
        const { J, cuerpos } = this.joltInterno, tmp = this.tmp;
        const forma = this.forma(c.forma);
        const movimiento = c.movimiento === 'dinamico' ? J.EMotionType_Dynamic : J.EMotionType_Static;
        const b = new J.BodyCreationSettings(forma, tmp(new J.RVec3(...c.p)), tmp(new J.Quat(...c.q)), movimiento, this.capa(c.capa));
        if (c.friccion !== undefined) b.mFriction = c.friccion;
        if (c.restitucion !== undefined) b.mRestitution = c.restitucion;
        if (c.movimiento === 'dinamico') {
            const I = c.inercia!;
            if (I.tipo !== 'desdeForma') {
                b.mOverrideMassProperties = J.EOverrideMassProperties_MassAndInertiaProvided;
                b.mMassPropertiesOverride.mMass = c.masa!;
                if (I.tipo === 'tensor') {   // tensor simétrico: columnas del bloque 3×3
                    const t = I.m, M = J.Mat44.prototype.sIdentity();
                    for (let k = 0; k < 3; k++) M.SetColumn3(k, tmp(new J.Vec3(t[0][k], t[1][k], t[2][k])));
                    b.mMassPropertiesOverride.mInertia = M;
                } else b.mMassPropertiesOverride.mInertia = J.Mat44.prototype.sScaleVec3(tmp(new J.Vec3(...I.d)));
            } else { b.mOverrideMassProperties = J.EOverrideMassProperties_CalculateInertia; b.mMassPropertiesOverride.mMass = c.masa!; }
            // lo que no se declara se queda con el valor por defecto de Jolt
            if (c.amortiguacion?.lineal !== undefined) b.mLinearDamping = c.amortiguacion.lineal;
            if (c.amortiguacion?.angular !== undefined) b.mAngularDamping = c.amortiguacion.angular;
            if (c.dormir !== undefined) b.mAllowSleeping = c.dormir;
            if (c.velocidadMax?.angular !== undefined) b.mMaxAngularVelocity = c.velocidadMax.angular;
            if (c.velocidadMax?.lineal !== undefined) b.mMaxLinearVelocity = c.velocidadMax.lineal;
            if (c.calidad) b.mMotionQuality = c.calidad === 'lineal' ? J.EMotionQuality_LinearCast : J.EMotionQuality_Discrete;
            if (c.factorGravedad !== undefined) b.mGravityFactor = c.factorGravedad;
            if (c.v0) b.mLinearVelocity = tmp(new J.Vec3(...c.v0));
            if (c.w0) b.mAngularVelocity = tmp(new J.Vec3(...c.w0));
        }
        if (c.grupo) b.mCollisionGroup = tmp(new J.CollisionGroup(this.grupos.get(c.grupo.tabla)!, c.grupo.grupo, c.grupo.subgrupo));
        const cuerpo = cuerpos.CreateBody(b); J.destroy(b);
        cuerpos.AddBody(cuerpo.GetID(), c.activar === false ? J.EActivation_DontActivate : J.EActivation_Activate);
        return cuerpo;
    }

    /** CreateConstraint + AddConstraint (`add` del origen). */
    private anadir(c: Jolt.TwoBodyConstraintSettings, a: string, b: string): Jolt.Constraint {
        const { J, cuerpos, sistema, cuerpo } = this.joltInterno;
        const k = cuerpos.CreateConstraint(c, cuerpo.get(a)!.GetID(), cuerpo.get(b)!.GetID()); J.destroy(c); sistema.AddConstraint(k); return k;
    }

    private crearJunta(j: Junta): Jolt.Constraint {
        const J = this.joltInterno.J, tmp = this.tmp;
        if (j.tipo === 'bisagra') {
            const c = new J.HingeConstraintSettings();
            c.mSpace = J.EConstraintSpace_WorldSpace;
            c.mPoint1 = c.mPoint2 = tmp(new J.RVec3(...j.punto));
            c.mHingeAxis1 = c.mHingeAxis2 = tmp(new J.Vec3(...j.eje)); c.mNormalAxis1 = c.mNormalAxis2 = tmp(new J.Vec3(...j.normal));
            if (j.limite) { c.mLimitsMin = j.limite[0]; c.mLimitsMax = j.limite[1]; }
            return J.castObject(this.anadir(c, j.a, j.b), J.HingeConstraint);
        }
        if (j.tipo === 'distancia') {
            const c = new J.DistanceConstraintSettings(); c.mSpace = J.EConstraintSpace_WorldSpace;
            c.mPoint1 = tmp(new J.RVec3(...j.puntoA)); c.mPoint2 = tmp(new J.RVec3(...j.puntoB)); c.mMinDistance = j.min; c.mMaxDistance = j.max;
            return J.castObject(this.anadir(c, j.a, j.b), J.DistanceConstraint);
        }
        if (j.tipo === 'rotula') {
            const c = new J.PointConstraintSettings(); c.mSpace = J.EConstraintSpace_WorldSpace;
            c.mPoint1 = c.mPoint2 = tmp(new J.RVec3(...j.punto));
            return J.castObject(this.anadir(c, j.a, j.b), J.PointConstraint);
        }
        if (j.tipo === 'cono') {   // ragdoll sim.ts:175–180
            const c = new J.SwingTwistConstraintSettings(); c.mSpace = J.EConstraintSpace_WorldSpace;
            c.mPosition1 = c.mPosition2 = tmp(new J.RVec3(...j.punto));
            c.mTwistAxis1 = c.mTwistAxis2 = tmp(new J.Vec3(...j.giro)); c.mPlaneAxis1 = c.mPlaneAxis2 = tmp(new J.Vec3(...j.plano));
            c.mNormalHalfConeAngle = j.conoNormal; c.mPlaneHalfConeAngle = j.conoPlano;
            c.mTwistMinAngle = j.giroMin; c.mTwistMaxAngle = j.giroMax;
            return this.anadir(c, j.a, j.b);
        }
        const u = new J.SixDOFConstraintSettings(); u.mSpace = J.EConstraintSpace_WorldSpace;
        u.mPosition1 = u.mPosition2 = tmp(new J.RVec3(...j.punto));
        u.mAxisX1 = u.mAxisX2 = tmp(new J.Vec3(...j.ejeX)); u.mAxisY1 = u.mAxisY2 = tmp(new J.Vec3(...j.ejeY));
        if (j.columpio) u.mSwingType = j.columpio === 'piramide' ? J.ESwingType_Pyramid : J.ESwingType_Cone;
        const eje = { TX: J.SixDOFConstraintSettings_EAxis_TranslationX, TY: J.SixDOFConstraintSettings_EAxis_TranslationY, TZ: J.SixDOFConstraintSettings_EAxis_TranslationZ,
            RX: J.SixDOFConstraintSettings_EAxis_RotationX, RY: J.SixDOFConstraintSettings_EAxis_RotationY, RZ: J.SixDOFConstraintSettings_EAxis_RotationZ };
        for (const f of j.fijos) u.MakeFixedAxis(eje[f]);
        for (const l of j.limitados ?? []) u.SetLimitedAxis(eje[l.eje], l.min, l.max);
        return this.anadir(u, j.a, j.b);
    }

    /** Como `motor()` del origen (sim.ts:125–130): muelle StiffnessAndDamping, par recortado, modo posición, objetivo 0. */
    private configurarMotor(a: Actuador) {
        const J = this.joltInterno.J, h = this.bisagra(a.junta), mo = h.GetMotorSettings(), sp = mo.mSpringSettings;
        sp.mMode = J.ESpringMode_StiffnessAndDamping; sp.mStiffness = a.rigidez; sp.mDamping = a.amortiguacion;
        mo.mMinTorqueLimit = -a.parMax; mo.mMaxTorqueLimit = a.parMax;
        h.SetMotorState(J.EMotorState_Position); h.SetTargetAngle(0);
    }

    private bisagra(id: string) { return this.joltInterno.junta.get(id) as Jolt.HingeConstraint; }
    private cuerpoJolt(id: string) {
        const b = this.joltInterno.cuerpo.get(id); if (!b) throw new DescripcionInvalida(`cuerpo "${id}" inexistente`); return b;
    }

    paso() { this.joltInterno.interfaz.Step(this.solver.dt, this.solver.sub); this.t += this.solver.dt; }

    /** Objetivos (rad) de varios actuadores a la vez; se aplican en el orden declarado de `actuadores`. */
    objetivos(lote: Record<string, number>) {
        for (const id of Object.keys(lote)) {
            if (!this.actuadores.has(id)) throw new DescripcionInvalida(`actuador "${id}" inexistente`);
            if (!Number.isFinite(lote[id])) throw new DescripcionInvalida(`objetivo no finito para "${id}" (${lote[id]})`);
        }
        for (const a of this.mecanismo.actuadores) if (a.id in lote) this.bisagra(a.junta).SetTargetAngle(lote[a.id]);
    }
    /** Objetivos vigentes (rad), en el orden declarado. */
    objetivosActuales(): Record<string, number> {
        const r: Record<string, number> = {};
        for (const a of this.mecanismo.actuadores) r[a.id] = this.bisagra(a.junta).GetTargetAngle();
        return r;
    }

    estado(): EstadoCuerpo[] {
        return this.dinamicos.map(id => {
            const b = this.cuerpoJolt(id), { p, q } = pose(b);
            return { cuerpo: id, p, q, v: v3(b.GetLinearVelocity()), w: v3(b.GetAngularVelocity()) };
        });
    }

    poner(estados: EstadoCuerpo[]) {
        for (const e of estados) {
            const b = this.cuerpoJolt(e.cuerpo);
            if (!this.dinamicos.includes(e.cuerpo)) throw new DescripcionInvalida(`"${e.cuerpo}" no es dinámico`);
            if (![...e.p, ...e.q, ...e.v, ...e.w].every(Number.isFinite)) throw new DescripcionInvalida(`estado no finito para "${e.cuerpo}"`);
            void b;
        }
        const { J, cuerpos } = this.joltInterno, tmp = this.tmp;
        for (const e of estados)
            cuerpos.SetPositionRotationAndVelocity(this.cuerpoJolt(e.cuerpo).GetID(), tmp(new J.RVec3(...e.p)), tmp(new J.Quat(...e.q)), tmp(new J.Vec3(...e.v)), tmp(new J.Vec3(...e.w)));
        this.liberar();
    }

    /** Pose de un cuerpo (lectura pura). */
    pose(cuerpo: string) { return pose(this.cuerpoJolt(cuerpo)); }
    /** Velocidad lineal y angular de un cuerpo (lectura pura, mundo). */
    velocidad(cuerpo: string): { v: V; w: V } { const b = this.cuerpoJolt(cuerpo); return { v: v3(b.GetLinearVelocity()), w: v3(b.GetAngularVelocity()) }; }

    /** Fuerza (en el centro de masas) y/o par sobre un cuerpo, solo durante el paso siguiente. */
    aplicarCarga(cuerpo: string, c: Carga) {
        const { J, cuerpos } = this.joltInterno, b = this.cuerpoJolt(cuerpo);
        const aMundo = (x: V): V => c.marco === 'local' ? qrot(pose(b).q, x) : x;
        if (c.fuerza) cuerpos.AddForce(b.GetID(), this.tmp(new J.Vec3(...aMundo(c.fuerza))), J.EActivation_Activate);
        if (c.par) cuerpos.AddTorque(b.GetID(), this.tmp(new J.Vec3(...aMundo(c.par))), J.EActivation_Activate);
        this.liberar();
    }

    private punto(x: Extremo): V {
        if ('mundo' in x) return x.mundo;
        const c = pose(this.cuerpoJolt(x.cuerpo));
        return x.local ? add(c.p, qrot(c.q, x.local)) : c.p;
    }

    leer(id: string): Lectura {
        const s = this.sensores.get(id); if (!s) throw new DescripcionInvalida(`sensor "${id}" inexistente`);
        const h = this.solver.dt / this.solver.sub, t = this.t;
        const lectura = (valor: number, unidad: string, marco: string, ventana: string, componentes?: number[]): Lectura => {
            const ok = Number.isFinite(valor);
            return { id, tipo: s.tipo, valor: ok ? valor : null, ...(componentes ? { componentes } : {}), unidad, marco, ventana, t,
                estado: ok ? 'ok' : 'no-finito', ...(ok ? {} : { causa: String(valor) as 'NaN' | 'Infinity' | '-Infinity' }) };
        };
        const instante = 'instante (tras el último paso)';
        switch (s.tipo) {
            case 'residuoLongitud': {
                // misma aritmética que gaps() del origen: tip = c.p + c.q·local, anc = f.p + f.q·local, | |tip − anc| − L |
                const f = pose(this.cuerpoJolt(s.b.cuerpo)), c = pose(this.cuerpoJolt(s.a.cuerpo));
                const pa = add(c.p, qrot(c.q, s.a.local)), pb = add(f.p, qrot(f.q, s.b.local));
                const d = len(sub(pa, pb)) - s.largo;
                return lectura(Math.abs(d), 'm', 'distancia entre dos puntos fijos a cuerpos (invariante)', instante);
            }
            case 'separacionAnclas': {
                const j = this.mecanismo.elementos.find(e => e.id === s.junta) as Junta & { tipo: 'rotula' }, an = this.anclasRotula.get(s.junta)!;
                const d = len(sub(this.punto({ cuerpo: j.a, local: an.a }), this.punto({ cuerpo: j.b, local: an.b })));
                return lectura(d, 'm', 'distancia entre el ancla vista desde a y desde b (invariante)', instante);
            }
            case 'deriva': {
                const ds = s.pares.map(par => len(sub(this.punto(par.a), this.punto(par.b))));
                return lectura(Math.max(...ds), 'm', 'máximo sobre los pares; componentes en el orden declarado', instante, ds);
            }
            case 'anguloBisagra':
                return lectura(this.bisagra(s.junta).GetCurrentAngle(), 'rad', 'ángulo relativo de la bisagra (0 en la pose de creación)', instante);
            case 'impulsoSobreSubpaso': {
                const l = (this.joltInterno.junta.get(s.junta) as Jolt.DistanceConstraint | Jolt.PointConstraint).GetTotalLambdaPosition() as unknown;
                const v = (typeof l === 'number' ? Math.abs(l) : len(v3(l as Jolt.Vec3))) / h;
                return lectura(v, 'N (impulso N·s / (dt/sub))', typeof l === 'number' ? 'módulo, a lo largo de la varilla' : 'módulo del vector (mundo)', 'último subpaso del último paso');
            }
            case 'impulsoMotorSobreSubpaso':
                return lectura(this.bisagra(this.actuadores.get(s.actuador)!.junta).GetTotalLambdaMotor() / h, 'N·m (impulso N·m·s / (dt/sub))', 'eje de la bisagra, con signo', 'último subpaso del último paso');
        }
    }

    destruir() { this.joltInterno.J.destroy(this.joltInterno.interfaz); }
}
