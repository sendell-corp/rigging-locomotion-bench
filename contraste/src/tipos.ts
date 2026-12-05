// Formato de descripción de un mecanismo: datos planos, tipados y serializables a JSON.
//
// Convenciones (obligatorias, se comprueban en `validar.ts`):
//   unidades SI (m, kg, kg·m², s, N, N·m), ángulos en radianes, cuaternión (x, y, z, w), todo en el marco del mundo en el
//   momento de crear la escena (puntos, ejes, poses). Los tensores de inercia son 3×3 simétricos, en el marco del mundo,
//   respecto al centro de masas, que es el origen del cuerpo.
//
// El ORDEN importa: `elementos` es una lista y su orden es el orden de creación en Jolt (cuerpos y juntas intercalados
// como en el código de origen); el solucionador recorre las restricciones en ese orden. `actuadores` se configuran en su
// orden, después de crear todos los elementos. Por eso son listas con `id`, no `Record`.
import type { V, Q, M3 } from './mate.ts';

export const VERSION_ESQUEMA = 1;

export type Forma =
    | { tipo: 'esfera'; radio: number }
    | { tipo: 'caja'; medias: V; radioConvexo: number }
    | { tipo: 'capsula'; mediaAltura: number; radio: number };     // eje local Y

export type Inercia =
    | { tipo: 'diagonal'; d: V }          // diag(d) en ejes del mundo
    | { tipo: 'tensor'; m: M3 }           // tensor completo (simétrico, definido positivo)
    | { tipo: 'desdeForma' };             // Jolt la calcula de la forma, escalada a `masa`

export interface Cuerpo {
    clase: 'cuerpo'; id: string;
    movimiento: 'estatico' | 'dinamico';
    forma: Forma; p: V; q: Q;
    capa?: string;                        // id de `mundo.colision.capas`; con colision 'ninguna', la única capa
    friccion?: number; restitucion?: number;
    grupo?: { tabla: string; grupo: number; subgrupo: number };   // CollisionGroup sobre una de `gruposFiltro`
    activar?: boolean;                    // AddBody con Activate (por defecto) o DontActivate (empieza dormido)
    // solo dinámicos:
    masa?: number; inercia?: Inercia;
    amortiguacion?: { lineal?: number; angular?: number };   // lo que falte queda con el valor de Jolt
    velocidadMax?: { lineal?: number; angular?: number };   // m/s y rad/s; lo que falte queda con el de Jolt
    dormir?: boolean;
    calidad?: 'discreta' | 'lineal';      // EMotionQuality: Discrete (Jolt) o LinearCast
    factorGravedad?: number;
    v0?: V; w0?: V;                       // velocidad inicial (m/s, rad/s, mundo) en los ajustes de creación
}

export type EjeSeisGdl = 'TX' | 'TY' | 'TZ' | 'RX' | 'RY' | 'RZ';

export type Junta =
    | { clase: 'junta'; tipo: 'bisagra'; id: string; a: string; b: string; punto: V; eje: V; normal: V; limite?: [number, number] }
    | { clase: 'junta'; tipo: 'distancia'; id: string; a: string; b: string; puntoA: V; puntoB: V; min: number; max: number }
    | { clase: 'junta'; tipo: 'rotula'; id: string; a: string; b: string; punto: V }
    // SixDOF de Jolt: ejes X e Y de la junta dados (Z = X × Y); `fijos` en el orden en que se llaman a MakeFixedAxis.
    // Un cardán es { fijos: ['TX','TY','TZ','RX'] } con X a lo largo de la varilla.
    // `columpio`: forma del límite de los dos giros de columpio (ESwingType); `limitados`: SetLimitedAxis en su orden.
    | { clase: 'junta'; tipo: 'seisgdl'; id: string; a: string; b: string; punto: V; ejeX: V; ejeY: V; fijos: EjeSeisGdl[];
        columpio?: 'cono' | 'piramide'; limitados?: { eje: EjeSeisGdl; min: number; max: number }[] }
    // SwingTwist de Jolt: eje de giro (twist) y eje del plano, semiángulos de cono (normal y plano) y rango de giro.
    | { clase: 'junta'; tipo: 'cono'; id: string; a: string; b: string; punto: V; giro: V; plano: V;
        conoNormal: number; conoPlano: number; giroMin: number; giroMax: number };

export type Elemento = Cuerpo | Junta;

/** Actuador de posición de Jolt sobre una bisagra: muelle (rigidez, amortiguación) con par recortado a ±parMax. */
export interface Actuador { id: string; junta: string; modo: 'posicion'; rigidez: number; amortiguacion: number; parMax: number }

/** Un punto fijo a un cuerpo (coordenadas locales del cuerpo, origen = centro de masas) o fijo en el mundo. */
export type Extremo = { cuerpo: string; local?: V } | { mundo: V };

export type Sensor =
    // | |pA − pB| − largo |, con pA y pB fijos a dos cuerpos (no a una junta). Es la definición histórica del «hueco» del
    // tobillo: con varillas rígidas mide igual punta de manivela ↔ ancla del pie, aunque haya una varilla con cuerpo entre
    // medias. No confundir con `separacionAnclas`.
    | { id: string; tipo: 'residuoLongitud'; a: { cuerpo: string; local: V }; b: { cuerpo: string; local: V }; largo: number }
    // Separación entre el ancla de una rótula vista desde a y desde b (anclas locales tomadas de la pose de creación).
    | { id: string; tipo: 'separacionAnclas'; junta: string }
    // Máximo, sobre una lista de pares, de la distancia entre dos extremos («deriva» de las bisagras).
    | { id: string; tipo: 'deriva'; pares: { a: Extremo; b: Extremo }[] }
    | { id: string; tipo: 'anguloBisagra'; junta: string }
    // |impulso de posición| del último subpaso dividido por dt/sub. Tiene unidades de fuerza, pero NO es la fuerza media
    // del paso: es el impulso de la última ventana de subpaso entre su duración.
    | { id: string; tipo: 'impulsoSobreSubpaso'; junta: string }
    // Impulso del motor del último subpaso dividido por dt/sub (con signo).
    | { id: string; tipo: 'impulsoMotorSobreSubpaso'; actuador: string };

/** Capas de objeto (en su orden: el índice es la ObjectLayer de Jolt), la fase amplia de cada una y qué pares chocan
 *  (EnableCollision en ese orden). Un par que no aparece no choca. */
export interface Colision { capas: { id: string; fase: number }[]; fases: number; chocan: [string, string][] }

/** Tabla de grupos (GroupFilterTable): `subgrupos` por grupo y los pares de subgrupos que no chocan entre sí dentro de un
 *  mismo grupo (DisableCollision en ese orden). Cuerpos de grupos distintos chocan siempre. */
export interface TablaGrupos { id: string; subgrupos: number; excluir: [number, number][] }

export interface Mundo {
    gravedad: V;
    colision: 'ninguna' | Colision;      // 'ninguna': una sola capa en la que nada choca
    maxCuerpos: number; maxParesCuerpos: number; maxContactos: number;
    dormir?: boolean;                    // PhysicsSettings.mAllowSleeping; si falta, el de Jolt (true)
    gruposFiltro?: TablaGrupos[];
}

export interface Mecanismo {
    esquema: typeof VERSION_ESQUEMA;
    nombre: string;
    unidades: 'SI'; angulos: 'rad'; cuaternion: 'xyzw';
    mundo: Mundo;
    elementos: Elemento[];
    actuadores: Actuador[];
    sensores: Sensor[];
}

export interface Solver {
    dt: number;          // s por paso (Step)
    sub: number;         // subpasos de colisión por paso: el solucionador entero corre `sub` veces con dt/sub
    vel: number;         // iteraciones de velocidad por subpaso (Jolt: 10)
    pos: number;         // iteraciones de posición por subpaso (Jolt: 2)
    baumgarte?: number;  // factor de corrección de posición (Jolt: 0,2); si falta, no se toca
    warmStart?: boolean; // Jolt: true; si falta, no se toca
}

/** Estado cinemático de un cuerpo: posición del centro de masas, orientación, velocidad lineal y angular (mundo). */
export interface EstadoCuerpo { cuerpo: string; p: V; q: Q; v: V; w: V }

export interface Lectura {
    id: string; tipo: Sensor['tipo'];
    valor: number | null;               // null si estado ≠ 'ok' (nunca Infinity ni NaN)
    componentes?: number[];             // p. ej. cada par de la deriva, en el orden declarado
    unidad: string; marco: string; ventana: string;
    t: number;                          // reloj de la escena al leer (s)
    estado: 'ok' | 'no-finito';
    causa?: 'NaN' | 'Infinity' | '-Infinity';   // solo si estado = 'no-finito': qué salió, sin perder información
}

export interface Carga { fuerza?: V; par?: V; marco: 'mundo' | 'local' }
