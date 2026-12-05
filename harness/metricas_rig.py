# Etapa 2 (pista R), v2: métricas del rig sobre una malla con esqueleto y pesos. Blender 4.2.0 (numpy + mathutils).
# blender -b -P metricas_rig.py -- <rig.glb|.fbx|.blend> <ficha.json> <ref.npz> <salida.json> [--sembrar DEFECTO] [--calibrar]
# Umbrales en umbrales.v2.json; los calibrados por malla (suavidad, sangrado base, intersecciones) salen de calibracion_rig.json,
# que se escribe corriendo SOLO el rig de referencia con --calibrar, antes de cualquier concursante. Espacio de la malla de
# entrada (Z arriba, m).
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np  # noqa: E402
from mathutils import Vector  # noqa: E402
from mathutils.bvhtree import BVHTree  # noqa: E402
from mathutils.kdtree import KDTree  # noqa: E402

import bcomun as bc  # noqa: E402

FWD = np.array([0.0, -1.0, 0.0])   # el personaje mira a -Y en Blender


def rot(axis, ang):
    a = axis / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


def hijos_de(padres):
    h = [[] for _ in padres]
    for i, p in enumerate(padres):
        if p >= 0:
            h[p].append(i)
    return h


def subarbol(hijos, b):
    out, pila = [], [b]
    while pila:
        x = pila.pop()
        out.append(x)
        pila += hijos[x]
    return out


def seg_dist(P, a, b):
    ab = b - a
    t = np.clip(((P - a) @ ab) / max(ab @ ab, 1e-12), 0, 1)
    return np.linalg.norm(P - (a + t[:, None] * ab), axis=1)


def normalizar(f, ref):
    """Similitud que lleva la caja de la malla del concursante a la de la malla de entrada (altura por Z, centro XY, suelo)."""
    V = f['V']
    ext = V.max(0) - V.min(0)
    eje_alto = int(np.argmax(ext))
    Vr = ref['V']
    s = (Vr[:, 2].max() - Vr[:, 2].min()) / ext[2]
    c = np.array([(V[:, 0].max() + V[:, 0].min()) / 2, (V[:, 1].max() + V[:, 1].min()) / 2, V[:, 2].min()])
    cr = np.array([(Vr[:, 0].max() + Vr[:, 0].min()) / 2, (Vr[:, 1].max() + Vr[:, 1].min()) / 2, Vr[:, 2].min()])
    T = lambda P: (P - c) * s + cr  # noqa: E731
    g = dict(f)
    g['V'], g['cabeza'], g['cola'] = T(V), T(f['cabeza']), T(f['cola'])
    return g, {'escala': float(s), 'eje_alto_xyz': 'xyz'[eje_alto], 'desplaz_m': (cr - c * s).tolist()}


def sembrar(f, defecto, rng, mapa):
    """Defectos sembrados (§3.4) sobre la instantánea del rig de referencia; los nombres salen de ficha['mapa']."""
    f = {k: (v.copy() if isinstance(v, np.ndarray) else list(v)) for k, v in f.items()}
    n = list(f['nombres'])
    ix0 = {x: i for i, x in enumerate(n)}
    ix = {k: ix0[v] for k, v in mapa.items()}
    ix.update(ix0)
    W = f['W']
    if defecto == 'pesos_brazos':        # mitad del peso de TODO el brazo izquierdo (brazo, antebrazo, mano, dedos) pasa al derecho
        def espejo(nm):
            for a_, b_ in (('_L', '_R'), ('_l', '_r'), ('.L', '.R'), ('.l', '.r')):
                if nm.endswith(a_):
                    return nm[:-len(a_)] + b_
            return None
        for a in subarbol(hijos_de(f['padres']), ix['brazo_sup_L']):
            b = ix0.get(espejo(n[a]) or '')
            if b is None:
                continue
            m = W[:, a] * 0.5
            W[:, a] -= m
            W[:, b] += m
    elif defecto == 'hueso_fuera':       # la mano izquierda (y su punta) 15 cm fuera del cuerpo
        for b in subarbol(hijos_de(f['padres']), ix['mano_L']):
            f['cabeza'][b] += [0.15, 0, 0]
            f['cola'][b] += [0.15, 0, 0]
    elif defecto == 'hueso_nulo':        # hueso de longitud 0 colgado del brazo, con 10 % del peso
        f['nombres'] = n + ['extra_nulo']
        f['padres'] = np.append(f['padres'], ix['brazo_sup_L'])
        f['cabeza'] = np.vstack([f['cabeza'], f['cabeza'][ix['brazo_sup_L']]])
        f['cola'] = np.vstack([f['cola'], f['cabeza'][ix['brazo_sup_L']] + [0, 0, 0.0005]])
        f['reposo'] = np.concatenate([f['reposo'], f['reposo'][ix['brazo_sup_L']][None]])
        extra = W[:, ix['brazo_sup_L']] * 0.1
        W[:, ix['brazo_sup_L']] -= extra
        f['W'] = np.c_[W, extra]
    elif defecto == 'sin_brazo':         # falta el brazo izquierdo: su peso va al pecho
        quitar = subarbol(hijos_de(f['padres']), ix['brazo_sup_L'])
        for b in quitar:
            W[:, ix['pecho']] += W[:, b]
        keep = [i for i in range(len(n)) if i not in quitar]
        remap = {o: k for k, o in enumerate(keep)}
        f['nombres'] = [n[i] for i in keep]
        f['padres'] = np.array([remap.get(f['padres'][i], -1) for i in keep])
        for k in ('cabeza', 'cola', 'reposo'):
            f[k] = f[k][keep]
        f['W'] = W[:, keep]
    elif defecto == 'pesos_sin_normalizar':   # 5 % de los vértices suman 0,7
        sel = rng.random(len(W)) < 0.05
        W[sel] *= 0.7
    elif defecto == 'ruido_pesos':       # ruido en los pesos (sin cambiar quién manda)
        nz = W > 0
        W[nz] = np.clip(W[nz] + rng.normal(0, 0.15, nz.sum()), 0.01, None)
        W /= W.sum(1, keepdims=True)
    elif defecto == 'raiz_doble':
        f['padres'][ix['brazo_sup_L']] = -1
    else:
        raise SystemExit('defecto desconocido ' + defecto)
    return f


def dentro(bvh, P, dirs, tol=0.0):
    """Prueba de dentro/fuera por paridad de cruces en 6 direcciones; mayoría (≥ 4 de 6). v2: un punto a menos de `tol` m
    de la superficie cuenta como dentro (dedos finos, pezuñas, huesos en la piel: las mallas reales no los envuelven)."""
    res = []
    for p in P:
        if tol > 0:
            hit = bvh.find_nearest(Vector(p))
            if hit[0] is not None and hit[3] <= tol:
                res.append(True)
                continue
        votos = 0
        for d in dirs:
            o, cnt = Vector(p), 0
            dv = Vector(d)
            for _ in range(64):
                hit = bvh.ray_cast(o, dv)
                if hit[0] is None:
                    break
                cnt += 1
                o = hit[0] + dv * 1e-5
            votos += cnt % 2
        res.append(votos >= 4)
    return np.array(res)


def intersecciones(V, F, C0, lejos):
    """Pares de triángulos que se cortan y que en reposo estaban a más de `lejos` m (centroides): así no cuentan las capas
    de ropa pegadas ni los cortes que ya traía la malla. Devuelve el conjunto de pares."""
    t = BVHTree.FromPolygons([tuple(v) for v in V], [tuple(x) for x in F], all_triangles=True)
    pares = t.overlap(t)
    out = set()
    for a, b in pares:
        if a < b and not (set(F[a]) & set(F[b])) and np.linalg.norm(C0[a] - C0[b]) > lejos:
            out.add((a, b))
    return out


def medir(f, ficha, ref, U, sweep=True):
    t0 = time.time()
    V, F, W = f['V'], f['F'], f['W']
    n = list(f['nombres'])
    padres = np.array(f['padres'])
    H = float(V[:, 2].max() - V[:, 2].min())
    hijos = hijos_de(padres)
    pesado = W.sum(0) > 1e-6
    r = {'huesos': len(n), 'huesos_con_peso': int(pesado.sum()), 'vertices': len(V), 'altura_m': H}

    # --- jerarquía
    raices = [i for i, p in enumerate(padres) if p < 0]
    eslabones = []   # (padre, hijo, a, b)
    for b in range(len(n)):
        for c in hijos[b]:
            eslabones.append((b, c, f['cabeza'][b], f['cabeza'][c]))
    nulos = [(n[b], n[c]) for b, c, a, e in eslabones if np.linalg.norm(e - a) < U['hueso_nulo_frac_altura'] * H and (pesado[b] or pesado[c])]
    unicos = len(set(n)) == len(n)
    valido = len(raices) == 1 and not nulos and unicos
    r['jerarquia'] = {'valida': valido, 'raices': [n[i] for i in raices], 'huesos_nulos': nulos, 'nombres_unicos': unicos}

    # --- segmentos por hueso con peso (eslabones a hijos, o la mitad de la cola si es hoja)
    segs = {b: [] for b in range(len(n))}
    for b, c, a, e in eslabones:
        if pesado[b]:
            segs[b].append((a, e))
    for b in range(len(n)):
        if pesado[b] and not segs[b]:
            # hoja: glTF no trae colas; se prolonga la dirección del padre un 15 % de su largo (igual para todos)
            p = padres[b]
            if p >= 0 and np.linalg.norm(f['cabeza'][b] - f['cabeza'][p]) > 1e-6:
                dp = f['cabeza'][b] - f['cabeza'][p]
                segs[b].append((f['cabeza'][b], f['cabeza'][b] + 0.15 * dp))
            else:
                segs[b].append((f['cabeza'][b], f['cabeza'][b] + 0.5 * (f['cola'][b] - f['cabeza'][b])))
    pes = [b for b in range(len(n)) if pesado[b]]

    # --- topología: hojas con peso; dos hojas son la misma extremidad si su ancestro común está a < 0,2·H de ambas
    hojas = [b for b in pes if not any(pesado[c] for c in subarbol(hijos, b) if c != b)]
    puntas = np.array([segs[b][0][1] for b in hojas])
    def ancestros(b):
        out = []
        while b >= 0:
            out.append(b)
            b = padres[b]
        return out
    anc = [ancestros(b) for b in hojas]
    grupo = list(range(len(hojas)))
    def raiz(i):
        while grupo[i] != i:
            i = grupo[i]
        return i
    for i in range(len(hojas)):
        for j in range(i + 1, len(hojas)):
            com = next((x for x in anc[i] if x in anc[j]), None)
            if com is None:
                continue
            c = f['cabeza'][com]
            if max(np.linalg.norm(puntas[i] - c), np.linalg.norm(puntas[j] - c)) < U['grupo_extremos_frac_altura'] * H:
                grupo[raiz(i)] = raiz(j)
    gs = {}
    for i in range(len(hojas)):
        gs.setdefault(raiz(i), []).append(i)
    z0 = V[:, 2].min()
    clases = {'piernas': 0, 'brazos': 0, 'cabeza': 0}
    for g in gs.values():
        z = (puntas[g][:, 2].mean() - z0) / H
        lat = abs(puntas[g][:, 0].mean() - (V[:, 0].max() + V[:, 0].min()) / 2) / H
        clases['piernas' if z < 0.2 else 'cabeza' if (z > 0.75 and lat < 0.08) else 'brazos'] += 1
    esperado = ficha['extremidades']
    r['topologia'] = {'extremos': clases, 'esperado': esperado, 'ok': clases == esperado, 'hojas': len(hojas)}

    # --- huesos dentro del cuerpo
    bvh = BVHTree.FromPolygons([tuple(v) for v in V], [tuple(x) for x in F], all_triangles=True)
    dirs = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]
    por_hueso, todos = {}, []
    ts = np.linspace(0.05, 0.95, 9)
    for b in pes:
        P = np.concatenate([a + ts[:, None] * (e - a) for a, e in segs[b]])
        d = dentro(bvh, P, dirs, U.get('dentro_tolerancia_frac_altura', 0) * H)
        por_hueso[n[b]] = float(d.mean())
        todos.append(d)
    todos = np.concatenate(todos)
    peor = min(por_hueso, key=por_hueso.get)
    r['dentro'] = {'pct_puntos': 100 * float(todos.mean()), 'pct_huesos_ok': 100 * float(np.mean([v >= 0.9 for v in por_hueso.values()])),
                   'peor_hueso': peor, 'peor_pct': 100 * por_hueso[peor], 'por_hueso': {k: round(100 * v, 1) for k, v in por_hueso.items()}}

    # --- simetría de articulaciones y de pesos (plano x = centro de la malla)
    xc = (V[:, 0].max() + V[:, 0].min()) / 2
    J = f['cabeza'][pes]
    M = J.copy()
    M[:, 0] = 2 * xc - M[:, 0]
    dj = np.linalg.norm(M[:, None] - J[None], axis=2)
    err = dj.min(1)
    espejo = {pes[i]: pes[int(dj[i].argmin())] for i in range(len(pes))}
    kd = KDTree(len(V))
    for i, v in enumerate(V):
        kd.insert(v, i)
    kd.balance()
    Wm = np.zeros_like(W)
    for b, m in espejo.items():
        Wm[:, m] += W[:, b]
    difs = []
    for i, v in enumerate(V):
        co, j, d = kd.find((2 * xc - v[0], v[1], v[2]))
        if d < 0.005:
            difs.append(0.5 * np.abs(W[i] - Wm[j]).sum())
    r['simetria'] = {'articulaciones_media_pct_altura': 100 * float(err.mean() / H), 'articulaciones_max_pct_altura': 100 * float(err.max() / H),
                     'pesos_asimetria_media_pct': 100 * float(np.mean(difs)) if difs else None, 'pares_vertice': len(difs)}

    # --- cobertura de pesos
    s = W.sum(1)
    nnz = (W > 1e-6).sum(1)
    ok = (np.abs(s - 1) <= 1e-3) & (nnz <= 4)
    r['cobertura'] = {'pct_ok': 100 * float(ok.mean()), 'pct_suma_mala': 100 * float((np.abs(s - 1) > 1e-3).mean()),
                      'pct_mas_de_4': 100 * float((nnz > 4).mean()), 'sin_peso': int((s < 1e-6).sum())}

    # --- sangrado: peso puesto en un hueso que está > 0,10·H más lejos que el hueso más cercano
    D = np.full((len(V), len(n)), np.inf)
    for b in pes:
        D[:, b] = np.min([seg_dist(V, a, e) for a, e in segs[b]], axis=0)
    dmin = D.min(1, keepdims=True)
    lejos = D > dmin + U['sangrado_margen_frac_altura'] * H
    masa = float(W.sum())
    r['sangrado'] = {'pct_masa': 100 * float((W * lejos).sum() / masa)}
    peores = {n[b]: round(100 * float((W[:, b] * lejos[:, b]).sum() / max(W[:, b].sum(), 1e-9)), 2) for b in pes}
    r['sangrado']['por_hueso_top'] = dict(sorted(peores.items(), key=lambda kv: -kv[1])[:4])

    # --- suavidad: energía de Dirichlet de los pesos sobre las aristas
    E = np.unique(np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), 1), axis=0)
    dW = W[E[:, 0]] - W[E[:, 1]]
    r['suavidad'] = {'energia_por_arista': float((dW ** 2).sum() / len(E))}

    # --- barrido de deformación: flexión ±60° y giro ±45° en el mundo, alrededor de la cabeza del hueso
    if sweep:
        L0 = np.linalg.norm(V[E[:, 0]] - V[E[:, 1]], axis=1)
        C0 = V[F].mean(1)
        base_int = intersecciones(V, F, C0, U['interseccion_lejos_m'])
        poses = []
        for b in pes:
            sub = subarbol(hijos, b)
            ws = W[:, sub].sum(1)
            if (ws > 0.5).mean() > 0.9 or (W[:, b] > 0.5).sum() < U['barrido_min_vertices']:
                continue
            h = f['cabeza'][b]
            a, e = segs[b][0]
            d = (e - a) / max(np.linalg.norm(e - a), 1e-9)
            flex = np.cross(d, FWD)
            flex = flex / np.linalg.norm(flex) if np.linalg.norm(flex) > 0.2 else np.array([1.0, 0, 0])
            for nombre, eje, ang in (('flex+', flex, 60), ('flex-', flex, -60), ('giro+', d, 45), ('giro-', d, -45)):
                R = rot(eje, np.radians(ang))
                Vd = V + ws[:, None] * (((V - h) @ R.T + h) - V)
                mov = np.linalg.norm(Vd - V, axis=1) > 1e-3
                if not mov.any():
                    continue
                ea = mov[E[:, 0]] | mov[E[:, 1]]
                L1 = np.linalg.norm(Vd[E[:, 0]] - Vd[E[:, 1]], axis=1)
                st = np.abs(L1 - L0)[ea] / np.maximum(L0[ea], 1e-9)
                ta = mov[F].any(1)
                def vol(X):
                    A, B, C = X[F[ta, 0]] - h, X[F[ta, 1]] - h, X[F[ta, 2]] - h
                    return np.einsum('ij,ij->i', A, np.cross(B, C)) / 6
                v0, v1 = vol(V), vol(Vd)
                dv = abs(v1.sum() - v0.sum()) / max(np.abs(v0).sum(), 1e-12)
                ni = len(intersecciones(Vd, F, C0, U['interseccion_lejos_m']) - base_int)
                poses.append({'hueso': n[b], 'pose': nombre, 'p95_aristas_pct': 100 * float(np.percentile(st, 95)),
                              'media_aristas_pct': 100 * float(st.mean()), 'volumen_pct': 100 * float(dv), 'intersecciones_nuevas': int(ni)})
        if poses:
            r['deformacion'] = {
                'poses': len(poses), 'intersecciones_reposo': len(base_int),
                'p95_aristas_pct_mediana': float(np.median([p['p95_aristas_pct'] for p in poses])),
                'p95_aristas_pct_max': float(max(p['p95_aristas_pct'] for p in poses)),
                'volumen_pct_mediana': float(np.median([p['volumen_pct'] for p in poses])),
                'volumen_pct_max': float(max(p['volumen_pct'] for p in poses)),
                'intersecciones_nuevas_mediana': float(np.median([p['intersecciones_nuevas'] for p in poses])),
                'poses_con_intersecciones_pct': 100 * float(np.mean([p['intersecciones_nuevas'] > 0 for p in poses])),
                'detalle': poses}

    # --- contra la referencia (informativa): chamfer entre articulaciones con peso
    if ref is not None and len(ref['nombres']):
        Jr = ref['cabeza'][np.array(ref['W']).sum(0) > 1e-6]
        d = np.linalg.norm(J[:, None] - Jr[None], axis=2)
        r['cd_j2j_cm'] = 100 * float((d.min(1).mean() + d.min(0).mean()) / 2)
    r['segundos'] = round(time.time() - t0, 1)
    return r


def veredicto(r, U):
    """Banderas «malo si…» del diseño, con los umbrales de umbrales.v1.json."""
    b = {}
    b['jerarquia'] = not r['jerarquia']['valida']
    b['topologia'] = not r['topologia']['ok']
    b['dentro'] = r['dentro']['peor_pct'] < U['dentro_min_pct']   # cada hueso con peso, ≥ 90 % de su segmento dentro
    b['simetria'] = r['simetria']['articulaciones_max_pct_altura'] > U['simetria_max_pct_altura']
    b['cobertura'] = r['cobertura']['pct_ok'] < U['cobertura_min_pct']
    b['sangrado'] = r['sangrado']['pct_masa'] > U['sangrado_max_pct'] + U.get('sangrado_base_ref_pct', 0)
    b['suavidad'] = None if U['suavidad_max_energia'] is None else r['suavidad']['energia_por_arista'] > U['suavidad_max_energia']
    d = r.get('deformacion')
    if d:
        b['deformacion'] = (d['volumen_pct_mediana'] > U['volumen_max_pct'] or d['p95_aristas_pct_mediana'] > U['aristas_p95_max_pct']
                            or d['intersecciones_nuevas_mediana'] > U['intersecciones_max'])
        b['deformacion_detalle'] = {'volumen': d['volumen_pct_mediana'] > U['volumen_max_pct'],
                                    'aristas': d['p95_aristas_pct_mediana'] > U['aristas_p95_max_pct'],
                                    'intersecciones': d['intersecciones_nuevas_mediana'] > U['intersecciones_max']}
    return b


if __name__ == '__main__':
    a = bc.args()
    src, ficha_p, ref_p, out = a[:4]
    defecto = a[a.index('--sembrar') + 1] if '--sembrar' in a else None
    aqui = os.path.dirname(os.path.abspath(__file__))
    UM = json.load(open(os.path.join(aqui, os.environ.get('BANCO_UMBRALES', 'umbrales.v2.json')), encoding='utf-8'))
    U = dict(UM['rig'])
    ficha = json.load(open(ficha_p, encoding='utf-8'))
    cal_p = os.path.join(aqui, 'calibracion_rig.json')
    cal = json.load(open(cal_p, encoding='utf-8')) if os.path.exists(cal_p) else {}
    c = cal.get(ficha['id']) or cal.get(ficha.get('calibracion_de', ''))
    if c and '--calibrar' not in a:
        U.update({k: c[k] for k in ('suavidad_max_energia', 'sangrado_base_ref_pct', 'intersecciones_max', 'aristas_p95_max_pct')})
    elif '--calibrar' not in a:
        raise SystemExit('falta la calibración de ' + ficha['id'] + ' (correr antes el rig de referencia con --calibrar)')
    ref = dict(np.load(ref_p, allow_pickle=False))
    ref['nombres'] = [str(x) for x in ref['nombres']]
    if src.endswith('.npz'):
        f = dict(np.load(src))
        f['nombres'] = [str(x) for x in f['nombres']]
    else:
        bc.importar(src)
        arm, piel = bc.armadura_y_mallas()
        if arm is None or not piel:
            bc.guardar_json(out, {'error': 'sin armadura o sin malla con piel', 'valido': False, 'banderas': {'jerarquia': True}})
            raise SystemExit(0)
        f = bc.foto(arm, piel)
    if f['W'].sum() < 1e-6:
        bc.guardar_json(out, {'error': 'ningún vértice tiene peso', 'banderas': {'jerarquia': True}, 'valido': False})
        raise SystemExit(0)
    f, norm = normalizar(f, ref)
    if defecto:
        f = sembrar(f, defecto, np.random.default_rng(7), ficha['mapa'])
    r = medir(f, ficha, ref, U, sweep='--sin-barrido' not in a)
    r['normalizacion'] = norm
    r['defecto_sembrado'] = defecto
    if '--calibrar' in a:
        # v2: umbrales por malla con su rig de referencia (misma regla que v1 en el piloto)
        cal[ficha['id']] = {'suavidad_max_energia': 2 * r['suavidad']['energia_por_arista'],
                            'sangrado_base_ref_pct': r['sangrado']['pct_masa'],
                            'intersecciones_max': max(2 * r['deformacion']['intersecciones_nuevas_mediana'], 10) if r.get('deformacion') else 101,
                            'aristas_p95_max_pct': max(U['aristas_p95_max_pct'], 1.1 * r['deformacion']['p95_aristas_pct_mediana']) if r.get('deformacion') else U['aristas_p95_max_pct'],
                            'regla': 'suavidad = 2x ref; sangrado = ref + 2 pp; intersecciones = 2x mediana ref (mínimo 10); aristas p95 = max(25 %, 1,1x ref)',
                            'ref_aristas_p95_mediana': r.get('deformacion', {}).get('p95_aristas_pct_mediana')}
        json.dump(cal, open(cal_p, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
        U.update({k: cal[ficha['id']][k] for k in ('suavidad_max_energia', 'sangrado_base_ref_pct', 'intersecciones_max', 'aristas_p95_max_pct')})
    r['banderas'] = veredicto(r, U)
    r['umbrales'] = UM.get('version', 'v2')
    r['umbrales_usados'] = {k: U[k] for k in ('suavidad_max_energia', 'sangrado_base_ref_pct', 'intersecciones_max', 'aristas_p95_max_pct')}
    bc.guardar_json(out, r)
    print('RIG OK', out, json.dumps(r['banderas']))
