# Referencia FUERA DEL RANKING: caminar procedural con el método de Forja (pasos planificados sobre la trayectoria, pies
# clavados en el apoyo, IK de dos huesos con polo hacia delante, altura de cadera limitada por el alcance de las piernas).
# Forja hoy anima criaturas de N patas; esta es su receta llevada a rigs humanoides. Conoce las
# métricas (pie plano y clavado), por eso no compite.
# python ref_procedural.py <ref.npz> <recto|giro|...> <salida.npz> [--ficha ficha.json] [--zancada 1.3] [--periodo 1.1]
# v2: con --ficha, ficha['mapa_proc'] traduce los nombres canónicos (pelvis, spine, chest, neck, head, thigh_L…) a los del
# rig; los huesos sin traducir siguen a su padre (FK rígida desde el reposo). El camino sale de terreno.py.
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import json  # noqa: E402
import terreno  # noqa: E402
FPS = 30.0


def trayectoria(nombre):
    return terreno.camino('giro' if nombre == 'giro' else 'recto')


def rot(axis, ang):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


def alinear(u, v):
    u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
    w, c = np.cross(u, v), float(u @ v)
    if np.linalg.norm(w) < 1e-9:
        return np.eye(3)
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


def suave(u):
    u = np.clip(u, 0, 1)
    return u * u * (3 - 2 * u)


ap = argparse.ArgumentParser()
ap.add_argument('ref'), ap.add_argument('tray'), ap.add_argument('salida')
ap.add_argument('--zancada', type=float, default=1.3)
ap.add_argument('--periodo', type=float, default=1.1)
ap.add_argument('--ficha')
a = ap.parse_args()
ref = dict(np.load(a.ref))
n = [str(x) for x in ref['nombres']]
ix = {x: i for i, x in enumerate(n)}
mapa = json.load(open(a.ficha, encoding='utf-8')).get('mapa_proc', {}) if a.ficha else {}
for canon, real in mapa.items():
    ix[canon] = n.index(real)
canon_de = {ix[c]: c for c in mapa}
padres = list(ref['padres'])
R0 = ref['reposo'][:, :3, :3]
H0 = ref['cabeza']
XY, rumbo = trayectoria(a.tray)
SUELO = terreno.suelo_de(a.tray)
s_acum = np.r_[0, np.cumsum(np.linalg.norm(np.diff(XY, axis=0), axis=1))]
L = s_acum[-1]
v = a.zancada / a.periodo
deber = 0.62                                   # fracción de apoyo de cada pie


def en(s):
    i = min(np.searchsorted(s_acum, np.clip(s, 0, L)), len(XY) - 1)
    return XY[i], rumbo[i]


def yaw(th):
    return rot([0, 0, 1], -th)      # mismo convenio que loco.rz: rumbo positivo gira hacia -X


ank_z = H0[ix['foot_L']][2]
lat = abs(H0[ix['foot_L']][0])
pierna = np.linalg.norm(H0[ix['shin_L']] - H0[ix['thigh_L']]) + np.linalg.norm(H0[ix['foot_L']] - H0[ix['shin_L']])


def pie(lado, t):
    """Posición del tobillo y rumbo del pie. Cada pie se apoya en s = v·(k·periodo + fase) y vuela entre apoyos."""
    fase = 0.0 if lado == 'L' else 0.5
    ciclo = t / a.periodo - fase
    k = np.floor(ciclo)
    u = ciclo - k                                   # 0..1 dentro del ciclo de este pie
    signo = 1 if lado == 'L' else -1

    def plant(kk):
        s = np.clip(v * a.periodo * (kk + fase) + 0.5 * a.zancada * deber, 0, L)
        p, th = en(s)
        lateral = (yaw(th) @ np.array([lat * signo, 0, 0]))[:2]          # +X en reposo, girado con el rumbo
        q = p + lateral
        return np.r_[q, ank_z + float(terreno.altura(SUELO, q[0], q[1]))], th
    if u < deber:
        return plant(k)
    w = suave((u - deber) / (1 - deber))
    (p0, t0), (p1, t1) = plant(k), plant(k + 1)
    p = p0 + (p1 - p0) * w
    # vuelo: por encima del suelo que pisa en cada punto (+9 cm en el centro) y nunca bajo el peldaño que cruza
    base = p0[2] + (p1[2] - p0[2]) * w
    suelo_aqui = ank_z + float(terreno.altura(SUELO, p[0], p[1]))
    p[2] = max(base, suelo_aqui, max(p0[2], p1[2]) * min(1.0, 4 * w * (1 - w) * 1.5)) + 0.09 * np.sin(np.pi * w)
    return p, t0 + (t1 - t0) * w


T = int(np.ceil(L / v * FPS)) + int(FPS)
fwd0 = np.array([0, -1.0, 0])
poses = np.zeros((T, len(n), 4, 4))
pel_z = []
datos = []
for f in range(T):
    t = f / FPS
    s = min(v * t, L)
    c, th = en(s)
    Y = yaw(th)
    pL, thL = pie('L', t)
    pR, thR = pie('R', t)
    fase = 2 * np.pi * t / a.periodo
    centro = 0.5 * (pL[:2] + pR[:2])
    pc = 0.7 * c + 0.3 * centro
    # cadera: lo más alta posible sin estirar del todo la pierna (98 % del largo), luego suavizada
    hz = []
    for p_, sg in ((pL, 1), (pR, -1)):
        hip_xy = pc + (Y @ np.array([sg * abs(H0[ix['thigh_L']][0]), 0, 0]))[:2]
        d = np.linalg.norm(p_[:2] - hip_xy)
        hz.append(p_[2] + np.sqrt(max((0.98 * pierna) ** 2 - d ** 2, 0.3)))
    pel_z.append(min(hz) - H0[ix['thigh_L']][2] + H0[ix['pelvis']][2])
    datos.append((t, pc, Y, th, pL, thL, pR, thR, fase))
pel_z = np.minimum(np.convolve(np.pad(pel_z, 4, mode='edge'), np.ones(9) / 9, mode='valid'), pel_z)   # suavizada sin pasar del alcance
pel_z = np.minimum(pel_z, H0[ix['pelvis']][2])

for f, (t, pc, Y, th, pL, thL, pR, thR, fase) in enumerate(datos):
    D = {}
    P = {}
    giro_pel = np.radians(4) * np.sin(fase)
    Rp = Y @ rot([0, 0, 1], giro_pel)
    P['pelvis'] = np.array([pc[0], pc[1], pel_z[f]]) + Y @ np.array([0.015 * np.sin(fase), 0, 0])
    D['pelvis'] = Rp
    D['root'] = Y
    P['root'] = np.array([pc[0], pc[1], 0.0])
    for b, par, contra in (('spine', 'pelvis', -0.5), ('chest', 'spine', -1.2), ('neck', 'chest', 0.0), ('head', 'neck', 0.0)):
        D[b] = Y @ rot([0, 0, 1], giro_pel * contra) if b in ('spine', 'chest') else Y
        P[b] = P[par] + D[par] @ (H0[ix[b]] - H0[ix[par]])
    lateral = Y @ np.array([1.0, 0, 0])
    adelante = Y @ fwd0
    for lado, pa, tha, sg in (('L', pL, thL, 1), ('R', pR, thR, -1)):
        th_ = 'thigh_' + lado
        hip = P['pelvis'] + D['pelvis'] @ (H0[ix[th_]] - H0[ix['pelvis']])
        l1 = np.linalg.norm(H0[ix['shin_' + lado]] - H0[ix[th_]])
        l2 = np.linalg.norm(H0[ix['foot_' + lado]] - H0[ix['shin_' + lado]])
        d = pa - hip
        dl = np.clip(np.linalg.norm(d), 1e-3, l1 + l2 - 1e-4)
        u = d / np.linalg.norm(d)
        cosA = (l1 ** 2 + dl ** 2 - l2 ** 2) / (2 * l1 * dl)
        polo = adelante - (adelante @ u) * u
        polo /= np.linalg.norm(polo)
        rod = hip + l1 * (cosA * u + np.sqrt(max(1 - cosA ** 2, 0)) * polo)
        tob = hip + u * dl
        D[th_] = alinear(Y @ (H0[ix['shin_' + lado]] - H0[ix[th_]]), rod - hip) @ Y
        D['shin_' + lado] = alinear(Y @ (H0[ix['foot_' + lado]] - H0[ix['shin_' + lado]]), tob - rod) @ Y
        D['foot_' + lado] = yaw(tha)
        P[th_], P['shin_' + lado], P['foot_' + lado] = hip, rod, tob
        # brazo contrario a la pierna
        ua, fa, ha = 'upper_arm_' + lado, 'forearm_' + lado, 'hand_' + lado
        bal = np.radians(18) * np.sin(fase + (0 if lado == 'L' else np.pi))
        Rch = D['chest']
        D[ua] = rot(lateral, bal) @ Rch
        D[fa] = rot(lateral, bal - np.radians(18)) @ Rch
        D[ha] = D[fa]
        P[ua] = P['chest'] + D['chest'] @ (H0[ix[ua]] - H0[ix['chest']])
        P[fa] = P[ua] + D[ua] @ (H0[ix[fa]] - H0[ix[ua]])
        P[ha] = P[fa] + D[fa] @ (H0[ix[ha]] - H0[ix[fa]])
    for i, b in enumerate(n):
        c = canon_de.get(i, b)
        if c in D:
            M = np.eye(4)
            M[:3, :3] = D[c] @ R0[i]
            M[:3, 3] = P[c]
        else:
            pa = padres[i]
            M = poses[f, pa] @ np.linalg.inv(ref['reposo'][pa]) @ ref['reposo'][i] if pa >= 0 else np.eye(4)
        poses[f, i] = M
np.savez(a.salida, nombres=np.array(n), reposo=ref['reposo'], poses=poses, fps=FPS, accion='procedural_forja', duracion=T / FPS)
print('REF PROCEDURAL OK', a.salida, 'cuadros', T, 'v', round(v, 3), 'm/s')
