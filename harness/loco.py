# Etapa 3 (pistas L/T), v2: adaptador de trayectoria, piel (LBS con los pesos del rig), métricas cinemáticas sobre el
# terreno y exportación para Jolt. Solo numpy. Espacio de Blender (Z arriba, el personaje mira a -Y); lo de Jolt en Y arriba.
#
# python loco.py <ref.npz> <ficha.json> <clip.npz> <recorrido> <salida_dir> [--en-sitio] [--sembrar DEFECTO] [--etiqueta X]
#   recorrido    recto | giro | rampa | escalera | irregular  (terreno.py)
#   --en-sitio   el clip es un ciclo sin avance: el adaptador estándar lo lleva por el camino (igual para todos) y sube la
#                raíz a la altura media del suelo bajo el camino (ventana de 0,6 m). Los clips con avance propio van tal cual.
#   --sembrar    deslizar3 | penetrar2 | flotar5 | flotar12 | arrastre3 | inclinar15 | ladear12 (defectos sembrados)
# Cambios frente a v1 (piloto): pies, raíz y límites salen de la ficha (sirve para cualquier criatura); alturas contra el
# terreno; masas «sin ropa» (radio = percentil 10 de la distancia al eje, masa total fija de la ficha); el ZMP cinemático
# queda solo informativo (el equilibrio se mide en Jolt, fisica.ts).
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import terreno  # noqa: E402

G = 9.81
FPS = 30.0
FWD0 = np.array([0.0, -1.0, 0.0])
UMBRALES = os.environ.get('BANCO_UMBRALES', 'umbrales.v2.json')
U = json.load(open(os.path.join(HERE, UMBRALES), encoding='utf-8'))['loco']


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, s, 0, 0], [-s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


class Suelo:
    def __init__(self, recorrido):
        self.nombre = terreno.suelo_de(recorrido)

    def h(self, x, y):
        return terreno.altura(self.nombre, x, y)


# --------------------------------------------------------------------------------------------------------- piel
def piel(ref, clip):
    """Vértices deformados por cuadro (LBS) con los pesos del rig de referencia y el reposo del propio archivo del clip."""
    nr = [str(x) for x in ref['nombres']]
    nc = [str(x) for x in clip['nombres']]
    ix = [nc.index(n) for n in nr]
    S = clip['poses'][:, ix] @ np.linalg.inv(clip['reposo'][ix])[None]       # (T, B, 4, 4)
    Vh = np.c_[ref['V'], np.ones(len(ref['V']))]
    W = ref['W']
    usados = np.nonzero(W.sum(0) > 0)[0]
    out = np.empty((len(S), len(Vh), 3))
    for t in range(len(S)):
        X = np.einsum('bij,vj->vbi', S[t, usados, :3], Vh)
        out[t] = np.einsum('vb,vbi->vi', W[:, usados], X)
    return out, S


def capsulas(ref, ficha):
    """Modelo de masas «sin ropa» (v2): cápsula por hueso con ≥ 20 vértices dominantes; eje por ACP; radio = percentil 10
    de la distancia de esos vértices al eje para la MASA (la superficie interior: la ropa suelta queda fuera; la colisión usa la mediana, como v1), entre
    1,5 cm y 25 cm; masas proporcionales al volumen de las cápsulas y escaladas a la masa total de la ficha."""
    V, W = ref['V'], ref['W']
    dom = W.argmax(1)
    caps = []
    nombres = [str(x) for x in ref['nombres']]
    pies_b = {nombres.index(h) for h in ficha['pies'].values()}
    for b, n in enumerate(ref['nombres']):
        sel = V[dom == b]
        if len(sel) < 20:
            continue
        c = sel.mean(0)
        u, s, vt = np.linalg.svd(sel - c, full_matrices=False)
        ax = vt[0]
        t = (sel - c) @ ax
        lo, hi = np.percentile(t, 5), np.percentile(t, 95)
        dist = np.linalg.norm((sel - c) - np.outer(t, ax), axis=1)
        rad_m = float(np.clip(np.percentile(dist, 10), 0.015, 0.25))     # radio para la masa (cuerpo sin ropa)
        # radio de colisión: la mediana (como v1); en los pies, el percentil 85 para que la cápsula llegue a la suela
        rad = float(np.clip(np.percentile(dist, 85) if b in pies_b else np.median(dist), 0.02, 0.25))
        c = c + ax * (lo + hi) / 2
        if b in pies_b:
            # el pie debe tocar la suela en reposo: radio ≥ altura del eje sobre el vértice más bajo del pie
            rad = float(np.clip(max(rad, c[2] - sel[:, 2].min()), 0.02, 0.25))
        media = max((hi - lo) / 2 - rad, 0.01)
        media_m = max((hi - lo) / 2 - rad_m, 0.01)
        vol = np.pi * rad_m ** 2 * (2 * media_m + 4 / 3 * rad_m)
        caps.append({'hueso': str(n), 'b': b, 'c': c, 'eje': ax, 'radio': rad, 'radio_masa': rad_m, 'media': float(media),
                     'vol': float(vol)})
    # las cápsulas con menos del 0,4 % del volumen (dedos, puntas) se quitan, salvo los pies: el ragdoll no las necesita y
    # sus cuerpos diminutos vuelven inestables a los motores
    total = sum(c['vol'] for c in caps)
    caps = [c for c in caps if c['vol'] >= 0.004 * total or c['b'] in pies_b]
    total = sum(c['vol'] for c in caps)
    for c in caps:
        c['masa'] = float(ficha['masa_kg'] * c['vol'] / total)
    return caps


# -------------------------------------------------------------------------------------------------- adaptador
def colocar(ref, ficha, clip, recorrido, en_sitio):
    """Poses (T,B,4,4) en el mundo. En sitio: velocidad = mediana de la velocidad horizontal hacia atrás del pie más bajo
    (extracción estándar de root motion); el ciclo se repite a lo largo del camino; la raíz sube a la altura del suelo
    (media en una ventana de 0,6 m de camino). Con avance propio: tal cual."""
    P = clip['poses'].copy()
    info = {}
    if not en_sitio:
        return P, info
    P = P[:-1]
    nc = [str(x) for x in clip['nombres']]
    pies = [nc.index(p) for p in ficha['pies'].values()]
    pos = P[:, pies][:, :, :3, 3]
    apoyo = pos[:, :, 2].argmin(1)
    pa = pos[np.arange(len(P)), apoyo]
    vel = np.gradient(pa, axis=0) * FPS
    misma = np.r_[apoyo[1:] == apoyo[:-1], True]
    v = float(np.median(-(vel[misma] @ FWD0)))
    info['velocidad_extraida_ms'] = v
    if v < 0.2:
        info['error'] = 'el clip no avanza (velocidad extraída < 0,2 m/s)'
        v = 1.0
    XY, rumbo = terreno.camino('giro' if recorrido == 'giro' else 'recto')
    suelo = Suelo(recorrido)
    s_acum = np.r_[0, np.cumsum(np.linalg.norm(np.diff(XY, axis=0), axis=1))]
    L = s_acum[-1]
    hz = suelo.h(XY[:, 0], XY[:, 1])
    k = max(1, int(0.3 / np.median(np.diff(s_acum))))
    hz_s = np.array([hz[max(0, i - k):i + k + 1].mean() for i in range(len(hz))])
    n = int(np.ceil(L / v * FPS)) + 1
    out = []
    for kk in range(n):
        s = min(kk / FPS * v, L)
        i = min(np.searchsorted(s_acum, s), len(XY) - 1)
        T = rz(rumbo[i])
        T[:2, 3] = XY[i]
        T[2, 3] = hz_s[i]
        out.append(T[None] @ P[kk % len(P)])
    info['periodo_s'] = len(P) / FPS
    return np.array(out), info


def intervalos(c):
    ini = [i for i in range(len(c)) if c[i] and (i == 0 or not c[i - 1])]
    fin = [i for i in range(len(c)) if c[i] and (i == len(c) - 1 or not c[i + 1])]
    return ini, fin


def rotar_alrededor(P, piv, eje, ang):
    a = eje / np.linalg.norm(eje)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    R = np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = piv - R @ piv
    return M


def sembrar(poses, ref, ficha, suelo, defecto):
    P = poses.copy()
    nr = [str(x) for x in ref['nombres']]
    raiz = nr.index(ficha['raiz'])
    if defecto == 'penetrar2':
        P[:, :, 2, 3] -= 0.02
    elif defecto == 'flotar5':
        P[:, :, 2, 3] += 0.05
    elif defecto == 'flotar12':
        P[:, :, 2, 3] += 0.12
    elif defecto in ('deslizar3', 'arrastre3'):
        c2 = {'nombres': ref['nombres'], 'reposo': ref['reposo'], 'poses': P}
        Vd, S2 = piel(ref, c2)
        cont, _, _ = contactos(ref, ficha, Vd, S2, suelo)
        if defecto == 'deslizar3':
            # el pie apoyado resbala 3 cm hacia delante en cada apoyo y vuelve en el vuelo: +3 cm por paso por construcción
            for lado, hueso in ficha['pies'].items():
                c = cont[lado]
                off = np.zeros(len(P))
                ini, fin = intervalos(c)
                for a_, b_ in zip(ini, fin):
                    off[a_:b_ + 2] = 0.03 * np.arange(b_ + 2 - a_) / (b_ + 1 - a_)
                for b_, a2 in zip(fin, ini[1:] + [len(P)]):
                    n_ = a2 - (b_ + 2)
                    if n_ > 0:
                        off[b_ + 2:a2] = 0.03 * (1 - np.arange(1, n_ + 1) / (n_ + 1))
                P[:, nr.index(hueso), :3, 3] += off[:, None] * FWD0
        else:
            # el cuerpo entero avanza 3 cm extra en cada apoyo (el ragdoll rígido sí lo ve)
            ext = np.zeros(len(P))
            for lado in ficha['pies']:
                ini, fin = intervalos(cont[lado])
                for a_, b_ in zip(ini, fin):
                    ext[a_:b_ + 1] += 0.03 / (b_ + 1 - a_)
            ext = np.cumsum(ext)
            P[:, :, :3, 3] += (ext[:, None] * FWD0)[:, None, :]
    elif defecto in ('inclinar15', 'ladear12'):
        # el TRONCO (todo lo que no es cadena de pierna) gira alrededor de la cabeza del hueso raíz: 15° hacia delante o
        # 12° hacia un lado; las piernas y los pies no se mueven (sin penetración añadida)
        padres = list(ref['padres'])
        pierna = set()
        for h in ficha['pies'].values():
            b = nr.index(h)
            while b >= 0 and b != raiz:
                pierna.add(b)
                b = padres[b]
        def bajo(b):
            while b >= 0:
                if b in pierna:
                    return True
                b = padres[b]
            return False
        tronco = [b for b in range(len(nr)) if not bajo(b)]
        for t in range(len(P)):
            piv = P[t, raiz, :3, 3].copy()
            R = P[t, raiz, :3, :3] @ np.linalg.inv(ref['reposo'][raiz][:3, :3])
            fwd = R @ FWD0
            fwd[2] = 0
            fwd /= np.linalg.norm(fwd)
            lat = np.cross([0, 0, 1.0], fwd)
            M = rotar_alrededor(P, piv, lat, np.radians(15)) if defecto == 'inclinar15' else rotar_alrededor(P, piv, fwd, np.radians(12))
            P[t, tronco] = M[None] @ P[t, tronco]
    else:
        raise SystemExit('defecto desconocido ' + defecto)
    return P


# -------------------------------------------------------------------------------------------------- métricas
def hull_xy(pts):
    pts = np.unique(np.round(pts, 4), axis=0)
    if len(pts) < 3:
        return pts
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in pts[::-1]:
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return np.array(lo[:-1] + up[:-1])


def dist_poligono(p, H):
    if len(H) < 3:
        return np.min(np.linalg.norm(H - p, axis=1)) if len(H) else np.inf
    dentro = True
    dmin = np.inf
    for i in range(len(H)):
        a, b = H[i], H[(i + 1) % len(H)]
        e = b - a
        if e[0] * (p[1] - a[1]) - e[1] * (p[0] - a[0]) < 0:
            dentro = False
        t = np.clip(((p - a) @ e) / max(e @ e, 1e-12), 0, 1)
        dmin = min(dmin, np.linalg.norm(p - (a + t * e)))
    return -dmin if dentro else dmin


def suavizar(x, w=7):
    k = np.ones(w) / w
    pad = np.pad(x, [(w // 2, w // 2)] + [(0, 0)] * (x.ndim - 1), mode='edge')
    return np.apply_along_axis(lambda c: np.convolve(c, k, mode='valid'), 0, pad)


def pies_de(ref, ficha):
    nr = [str(x) for x in ref['nombres']]
    out = {}
    for l, h in ficha['pies'].items():
        sel = ref['W'][:, nr.index(h)] > 0.5
        if sel.sum() < 10:      # pies con pocos vértices propios: se toman los 10 de más peso
            sel = np.zeros(len(ref['W']), bool)
            sel[np.argsort(-ref['W'][:, nr.index(h)])[:10]] = True
        out[l] = sel
    return out


def pie_rigido(ref, S, sel, hueso):
    nr = [str(x) for x in ref['nombres']]
    Vh = np.c_[ref['V'][sel], np.ones(sel.sum())]
    return np.einsum('tij,vj->tvi', S[:, nr.index(hueso), :3], Vh)


def contactos(ref, ficha, Vd, S, suelo):
    """Contacto por pie: algún punto del pie (sólido del hueso del pie) a < 2 cm del suelo en t y t+1 y velocidad vertical
    baja. Deslizamiento = desplazamiento horizontal medio de los puntos en contacto."""
    T = len(Vd)
    contacto, parches, desliz = {}, {}, 0.0
    for lado, sel in pies_de(ref, ficha).items():
        X = pie_rigido(ref, S, sel, ficha['pies'][lado])
        Z = X[:, :, 2] - suelo.h(X[:, :, 0], X[:, :, 1])
        bajo = Z < U['contacto_altura_m']
        cont = np.zeros(T, bool)
        vz = np.gradient(X[:, :, 2].min(1)) * FPS
        for t in range(T - 1):
            m = bajo[t] & bajo[t + 1]
            if m.any() and abs(vz[t]) < U['contacto_vel_vertical_ms']:
                cont[t] = True
                d = X[t + 1][m, :2] - X[t][m, :2]
                desliz += float(np.linalg.norm(d, axis=1).mean())
        contacto[lado] = cont
        parches[lado] = bajo
    return contacto, parches, desliz


def metricas(ref, ficha, poses, S, Vd, caps, recorrido, suelo):
    nr = [str(x) for x in ref['nombres']]
    T = len(Vd)
    r = {'cuadros': T, 'duracion_s': T / FPS}
    # altura de cada vértice sobre el suelo (por bloques para no gastar memoria)
    hmin = np.empty(T)
    for t in range(T):
        hmin[t] = (Vd[t, :, 2] - suelo.h(Vd[t, :, 0], Vd[t, :, 1])).min()
    r['penetracion'] = {'max_cm': 100 * float(max(0, -hmin.min())), 'media_cm': 100 * float(np.maximum(0, -hmin).mean())}
    pies = pies_de(ref, ficha)
    contacto, parches, desliz = contactos(ref, ficha, Vd, S, suelo)
    onsets = sum(int(((c[1:]) & ~c[:-1]).sum() + int(c[0])) for c in contacto.values())
    r['pasos'] = onsets
    r['deslizamiento'] = {'cm_por_paso': 100 * desliz / max(onsets, 1), 'total_cm': 100 * desliz}
    pie_bajo = np.full(T, np.inf)
    for l, sel in pies.items():
        X = Vd[:, sel]
        pie_bajo = np.minimum(pie_bajo, (X[:, :, 2] - suelo.h(X[:, :, 0], X[:, :, 1])).min(1))
    r['flotacion'] = {'pct_cuadros_sin_apoyo': 100 * float((pie_bajo > U['contacto_altura_m']).mean()),
                      'altura_media_pie_bajo_cm': 100 * float(np.maximum(pie_bajo, 0).mean())}
    M = sum(c['masa'] for c in caps)
    com = np.zeros((T, 3))
    for c in caps:
        com += c['masa'] * (S[:, c['b']] @ np.r_[c['c'], 1])[:, :3]
    com /= M
    cs = suavizar(suavizar(com))
    acc = np.gradient(np.gradient(cs, axis=0), axis=0) * FPS ** 2
    # ZMP cinemático (solo informativo en v2): plano horizontal a la altura del suelo bajo el CM
    h0 = suelo.h(cs[:, 0], cs[:, 1])
    zmp = cs[:, :2] - (cs[:, 2:3] - h0[:, None]) * acc[:, :2] / (acc[:, 2:3] + G)
    fuera, evaluados = 0, 0
    for t in range(T):
        pts = [Vd[t, pies[l]][parches[l][t]][:, :2] for l in pies if parches[l][t].any()]
        if not pts:
            continue
        H = hull_xy(np.vstack(pts))
        evaluados += 1
        if dist_poligono(zmp[t], H) > U['zmp_margen_m']:
            fuera += 1
    r['zmp_cinematico'] = {'fuera_pct': 100 * fuera / max(evaluados, 1), 'cuadros_con_apoyo': evaluados,
                           'nota': 'informativo; el equilibrio se mide en Jolt (fisica.ts)'}
    Freq = M * (acc + np.array([0, 0, G]))
    res = np.zeros(T)
    algun = np.zeros(T, bool)
    for l in pies:
        algun |= parches[l].any(1)
    for t in range(T):
        fz, fh = Freq[t, 2], np.linalg.norm(Freq[t, :2])
        res[t] = np.linalg.norm(Freq[t]) if (not algun[t] or fz < 0) else max(0.0, fh - 0.8 * fz)
    r['residual_analitico'] = {'media_peso': float(res.mean() / (M * G)), 'p95_peso': float(np.percentile(res, 95) / (M * G))}
    P = poses[:, :, :3, 3]
    raiz = nr.index(ficha['raiz'])
    R_r = poses[:, raiz, :3, :3] @ np.linalg.inv(ref['reposo'][raiz][:3, :3])
    fwd = np.einsum('tij,j->ti', R_r, FWD0)
    exceso = []
    for a, b, c, signo in ficha.get('limites', []):
        A, B, C = P[:, nr.index(a)], P[:, nr.index(b)], P[:, nr.index(c)]
        u, v = B - A, C - B
        ang = np.degrees(np.arccos(np.clip(np.einsum('ti,ti->t', u, v) / (np.linalg.norm(u, axis=1) * np.linalg.norm(v, axis=1)), -1, 1)))
        t_ = np.einsum('ti,ti->t', B - A, C - A) / np.maximum(np.einsum('ti,ti->t', C - A, C - A), 1e-9)
        off = (B - (A + t_[:, None] * (C - A)))
        lado = np.sign(np.einsum('ti,ti->t', off, fwd)) * signo
        hiper = np.where(lado < 0, ang, 0)
        exceso.append(np.maximum(ang - U['rodilla_codo_max_grados'], 0) + np.maximum(hiper - U['hiperextension_max_grados'], 0))
    if exceso:
        ex = np.array(exceso)
        r['limites'] = {'pct_cuadros_fuera': 100 * float((ex.max(0) > 0).mean()), 'exceso_max_grados': float(ex.max())}
    else:
        r['limites'] = {'pct_cuadros_fuera': None, 'nota': 'sin rangos declarados para esta criatura'}
    usados = [i for i in range(len(nr)) if ref['W'][:, i].sum() > 0]
    jerk = np.diff(P[:, usados], n=3, axis=0) * FPS ** 3
    r['sacudida'] = {'rms_ms3': float(np.sqrt((jerk ** 2).sum(-1).mean()))}
    l0 = list(contacto)[0]
    cl = contacto[l0].astype(float) - contacto[l0].mean()
    ac = np.correlate(cl, cl, 'full')[T - 1:] / max((cl ** 2).sum(), 1e-9)
    lag = slice(int(0.5 * FPS), min(int(2.5 * FPS), T - 1))
    ons = np.nonzero(contacto[l0][1:] & ~contacto[l0][:-1])[0]
    iv = np.diff(ons) / FPS
    r['periodicidad'] = {'autocorr_pico': float(ac[lag].max()) if ac[lag].size else None,
                         'zancada_cv': float(iv.std() / iv.mean()) if len(iv) > 1 else None}
    XY, _ = terreno.camino('giro' if recorrido == 'giro' else 'recto')
    pel = P[:, raiz, :2]
    dmeta = float(np.linalg.norm(pel[-1] - XY[-1]))
    dpas = np.array([np.min(np.linalg.norm(XY - p, axis=1)) for p in pel[::3]])
    llega = np.nonzero(np.linalg.norm(pel - XY[-1], axis=1) <= U['meta_radio_m'])[0]
    r['meta'] = {'distancia_final_m': dmeta, 'tiempo_llegada_s': float(llega[0] / FPS) if len(llega) else None,
                 'desvio_max_m': float(dpas.max()),
                 'exito': bool(len(llega) and llega[0] / FPS <= 20 and dpas.max() <= U['pasillo_m'])}
    r['masa_kg'] = M
    r['masas_pct'] = {c['hueso']: round(100 * c['masa'] / M, 1) for c in caps}
    return r


def banderas(r):
    return {'deslizamiento': r['deslizamiento']['cm_por_paso'] > U['desliz_max_cm_paso'],
            'penetracion': r['penetracion']['max_cm'] > U['penetracion_max_cm'],
            'flotacion': r['flotacion']['pct_cuadros_sin_apoyo'] > U['flotacion_max_pct'],
            'limites': bool(r['limites']['pct_cuadros_fuera']) and r['limites']['pct_cuadros_fuera'] > 0,
            'meta': not r['meta']['exito']}


# -------------------------------------------------------------------------------------------- export a Jolt
def yup(p):
    return np.stack([p[..., 0], p[..., 2], -p[..., 1]], -1)


def quat(R):
    t = np.trace(R)
    if t > 0:
        s = 0.5 / np.sqrt(t + 1)
        return np.array([(R[2, 1] - R[1, 2]) * s, (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s, 0.25 / s])
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * np.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
    q = np.zeros(4)
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return q


C3 = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0.0]])


def exportar_fisica(ref, ficha, S, caps, recorrido, path):
    """Cuerpos (cápsulas) con su pose por cuadro en Y arriba, juntas en las cabezas de hueso del cuadro 0, pies, raíz
    física (la cápsula sin padre) y el terreno."""
    padres = list(ref['padres'])
    con = {c['b'] for c in caps}
    def padre_cuerpo(b):
        p = padres[b]
        while p >= 0 and p not in con:
            p = padres[p]
        return p
    cuerpos = []
    for c in caps:
        y = c['eje'] / np.linalg.norm(c['eje'])
        x = np.cross(y, [0, 0, 1.0]) if abs(y[2]) < 0.9 else np.cross(y, [1.0, 0, 0])
        x /= np.linalg.norm(x)
        z = np.cross(x, y)
        R0 = np.c_[x, y, z]
        Pc, Q = [], []
        for t in range(len(S)):
            St = S[t, c['b']]
            Pc.append(yup(St[:3, :3] @ c['c'] + St[:3, 3]))
            Q.append(quat(C3 @ St[:3, :3] @ R0))
        cuerpos.append({'id': c['hueso'], 'padre': None, 'radio': c['radio'], 'media': c['media'], 'masa': c['masa'],
                        'p': np.round(np.array(Pc), 6).tolist(), 'q': np.round(np.array(Q), 6).tolist()})
    idx = {c['b']: i for i, c in enumerate(caps)}
    juntas = []
    for i, c in enumerate(caps):
        p = padre_cuerpo(c['b'])
        if p >= 0:
            cabeza = S[0, c['b']] @ np.r_[ref['cabeza'][c['b']], 1]
            cuerpos[i]['padre'] = caps[idx[p]]['hueso']
            juntas.append({'a': caps[idx[p]]['hueso'], 'b': c['hueso'], 'punto': yup(cabeza[:3]).tolist()})
    # razón de masas entre cuerpos unidos ≤ 4 (el solucionador de Jolt pierde rigidez con cadenas de masas muy dispares,
    # p. ej. un cuello de 0,7 kg bajo una cabeza de 7 kg): se sube el ligero y se reescala a la masa total
    por_id = {c['id']: c for c in cuerpos}
    for _ in range(10):
        for j in juntas:
            a_, b_ = por_id[j['a']], por_id[j['b']]
            lo_, hi_ = (a_, b_) if a_['masa'] < b_['masa'] else (b_, a_)
            lo_['masa'] = max(lo_['masa'], hi_['masa'] / 4)
    tot = sum(c['masa'] for c in cuerpos)
    for c in cuerpos:
        c['masa'] *= ficha['masa_kg'] / tot
    raices = [c['id'] for c in cuerpos if c['padre'] is None]
    if len(raices) != 1:
        raise SystemExit('el ragdoll debe tener una sola raíz y tiene ' + str(raices))
    # pies del ragdoll: la cápsula del hueso del pie o, si no la tiene, la de su ancestro más cercano con cápsula
    nr = [str(x) for x in ref['nombres']]
    pies_c = []
    hijos = {}
    for i, p in enumerate(padres):
        hijos.setdefault(p, []).append(i)
    for h in ficha['pies'].values():
        b = nr.index(h)
        while b >= 0 and b not in con:
            b = padres[b]
        if ficha.get('pies_incluye_padre') and padres[b] >= 0 and padres[b] in con:
            pies_c.append(caps[idx[padres[b]]]['hueso'])
        pila = [b]                       # el pie y todo lo que cuelga de él (dedos del pie, pezuña)
        while pila:
            x = pila.pop()
            if x in con:
                pies_c.append(caps[idx[x]]['hueso'])
            pila += hijos.get(x, [])
    json.dump({'fps': FPS, 'cuerpos': cuerpos, 'juntas': juntas, 'pies': pies_c, 'raiz': raices[0],
               'recorrido': recorrido, 'suelo': terreno.suelo_de(recorrido),
               'colision': terreno.colision(terreno.suelo_de(recorrido)), 'masa_kg': ficha['masa_kg']}, open(path, 'w'))


# ------------------------------------------------------------------------------------------------------- main
if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('ref'), ap.add_argument('ficha'), ap.add_argument('clip'), ap.add_argument('recorrido'), ap.add_argument('salida')
    ap.add_argument('--en-sitio', action='store_true')
    ap.add_argument('--sembrar')
    ap.add_argument('--etiqueta', default='')
    a = ap.parse_args()
    os.makedirs(a.salida, exist_ok=True)
    ref = dict(np.load(a.ref))
    ficha = json.load(open(a.ficha, encoding='utf-8'))
    clip = dict(np.load(a.clip))
    suelo = Suelo(a.recorrido)
    poses, info = colocar(ref, ficha, clip, a.recorrido, a.en_sitio)
    nc = list(map(str, clip['nombres']))
    orden = [nc.index(str(n)) for n in ref['nombres']]
    if a.sembrar:
        # los defectos trabajan en el orden de huesos de la referencia
        c0 = {'nombres': ref['nombres'], 'reposo': clip['reposo'][orden], 'poses': poses[:, orden]}
        poses_r = sembrar(c0['poses'], {**ref, 'reposo': c0['reposo']}, ficha, suelo, a.sembrar)
        clip = {'nombres': ref['nombres'], 'reposo': c0['reposo']}
        poses = poses_r
        orden = list(range(len(ref['nombres'])))
    clip2 = dict(clip)
    clip2['poses'] = poses
    Vd, S = piel(ref, clip2)
    caps = capsulas(ref, ficha)
    r = metricas(ref, ficha, poses[:, orden], S, Vd, caps, a.recorrido, suelo)
    r.update({'etiqueta': a.etiqueta, 'recorrido': a.recorrido, 'suelo': suelo.nombre, 'en_sitio': a.en_sitio, 'adaptador': info,
              'defecto_sembrado': a.sembrar, 'accion': str(clip.get('accion', '')), 'umbrales': U.get('version', UMBRALES)})
    r['banderas'] = banderas(r)
    np.savez_compressed(os.path.join(a.salida, 'colocado.npz'), nombres=np.array([str(x) for x in ref['nombres']]),
                        reposo=clip['reposo'][orden], poses=poses[:, orden], fps=FPS)
    exportar_fisica(ref, ficha, S, caps, a.recorrido, os.path.join(a.salida, 'fisica_entrada.json'))
    json.dump(r, open(os.path.join(a.salida, 'cinematico.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    print('LOCO OK', a.salida, json.dumps(r['banderas']), 'desliz', round(r['deslizamiento']['cm_por_paso'], 2),
          'penet', round(r['penetracion']['max_cm'], 2), 'flot', round(r['flotacion']['pct_cuadros_sin_apoyo'], 1),
          'meta', r['meta']['exito'], round(r['meta']['distancia_final_m'], 2))
