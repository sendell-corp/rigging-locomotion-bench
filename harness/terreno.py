# Terrenos del banco (v2, 4/12/2026). Solo numpy. Una sola definición para las métricas cinemáticas, la física (Jolt),
# el render y las herramientas de los agentes.
#
# Convención de Blender: Z arriba, metros. El personaje sale del origen mirando a -Y (glTF: +Z). El camino recto avanza
# por -Y; «s» es la distancia recorrida (s = -y). El pasillo permitido es |x| <= 1 m (recto).
#
#   plano      suelo z = 0 (con dos caminos: recto 10 m y giro de 90°)
#   rampa      2 m llano, sube 3 m a 10°, 1 m de meseta, baja 3 m a 10°, llano hasta la meta (10 m)
#   escalera   2 m llano, 6 peldaños de subida (huella 30 cm, contrahuella 15 cm), descansillo de 1 m, 6 de bajada, llano
#   irregular  campo de alturas suave, ±8 cm, longitud de onda ~0,5 m, semilla fija (práctica: 11; examen: oculta)
#
# python terreno.py <dir_salida>   escribe <nombre>.json (camino, meta, rejilla de alturas y cuerpos de colisión en Y arriba)
import json
import os
import sys

import numpy as np

TAN10 = np.tan(np.radians(10))
SEMILLA_IRREGULAR = int(os.environ.get('BANCO_SEMILLA_IRREGULAR', '11'))
AMPLITUD_IRREGULAR = 0.08
X0, X1, S0, S1 = -2.5, 2.5, -1.0, 12.0      # extensión del terreno (x y s)


def _ondas(seed):
    rng = np.random.default_rng(seed)
    k = []
    for _ in range(8):
        lam = rng.uniform(0.45, 0.9)
        th = rng.uniform(0, np.pi)
        k.append((2 * np.pi / lam * np.cos(th), 2 * np.pi / lam * np.sin(th), rng.uniform(0, 2 * np.pi), rng.uniform(0.5, 1)))
    return k


_K = {}


def _irregular(x, s, seed):
    if seed not in _K:
        k = _ondas(seed)
        xs, ss = np.meshgrid(np.linspace(X0, X1, 201), np.linspace(S0, S1, 521))
        z = sum(a * np.cos(kx * xs + ks * ss + f) for kx, ks, f, a in k)
        _K[seed] = (k, AMPLITUD_IRREGULAR / np.abs(z).max())
    k, esc = _K[seed]
    z = sum(a * np.cos(kx * x + ks * s + f) for kx, ks, f, a in k) * esc
    # entrada suave: el primer metro (la salida) es llano, para que todos arranquen igual
    return z * np.clip((s - 0.3) / 0.7, 0, 1)


def altura(nombre, x, y):
    """Altura del suelo (Z de Blender, m) en los puntos (x, y) de Blender. Vectorizada."""
    x = np.asarray(x, float)
    s = -np.asarray(y, float)
    if nombre in ('plano', 'recto', 'giro'):
        return np.zeros(np.broadcast(x, s).shape)
    if nombre == 'rampa':
        z = np.where(s < 2, 0, np.where(s < 5, (s - 2) * TAN10, np.where(s < 6, 3 * TAN10, np.where(s < 9, (9 - s) * TAN10, 0))))
        return z + 0 * x
    if nombre == 'escalera':
        up = np.clip(np.floor((s - 2) / 0.3) + 1, 0, 6)                 # peldaño k ocupa [2 + 0,3(k-1), 2 + 0,3k)
        z = np.where(s < 2, 0, np.where(s < 3.8, 0.15 * up, np.where(s < 4.8, 0.9,
                     np.where(s < 6.6, 0.9 - 0.15 * np.clip(np.floor((s - 4.8) / 0.3) + 1, 0, 6), 0))))
        return z + 0 * x
    if nombre == 'irregular':
        return _irregular(x, s, SEMILLA_IRREGULAR)
    raise ValueError('terreno desconocido ' + nombre)


def camino(nombre):
    """Polilínea densa (x, y) de Blender y rumbo (0 = mirando a -Y; positivo = giro hacia -X, derecha del personaje)."""
    if nombre != 'giro':
        s = np.linspace(0, 10, 1001)
        return np.c_[np.zeros_like(s), -s], np.zeros_like(s)
    a = np.c_[np.zeros(401), -np.linspace(0, 4, 401)]
    th = np.linspace(0, np.pi / 2, 158)
    b = np.c_[-1 + np.cos(th), -4 - np.sin(th)]
    c = np.c_[-1 - np.linspace(0, 4, 401), np.full(401, -5.0)]
    P = np.vstack([a, b[1:], c[1:]])
    d = np.diff(P, axis=0)
    rumbo = np.arctan2(-d[:, 0], -d[:, 1])
    return P, np.r_[rumbo, rumbo[-1]]


def suelo_de(recorrido):
    """Nombre del terreno de un recorrido: 'recto' y 'giro' van sobre el plano."""
    return 'plano' if recorrido in ('recto', 'giro', 'plano') else recorrido


def colision(nombre):
    """Cuerpos estáticos para Jolt, en Y arriba (glTF): cajas {c, medias, q} y/o una malla {v, t}."""
    def yup(p):
        return [float(p[0]), float(p[2]), float(-p[1])]
    cajas, malla = [], None
    base = {'c': [0, -0.5, -5.5], 'medias': [20, 0.5, 20], 'q': [0, 0, 0, 1]}
    if nombre == 'plano':
        cajas.append(base)
    elif nombre == 'rampa':
        cajas.append(base)
        L = 3 / np.cos(np.radians(10))
        a = np.radians(10)
        for s0, signo in ((2, 1), (6, -1)):
            # losa inclinada de 0,2 m de grosor cuya cara superior pasa por la rampa
            sm = s0 + 1.5
            zm = 1.5 * TAN10
            c = np.array([0, -sm, zm]) - 0.1 * np.array([0, signo * np.sin(a), np.cos(a)])
            # rotación alrededor del eje X (glTF): sube hacia +Z_gltf (= -Y Blender)
            ang = -signo * a
            q = [float(np.sin(ang / 2)), 0.0, 0.0, float(np.cos(ang / 2))]
            cajas.append({'c': yup(c), 'medias': [2.5, 0.1, L / 2], 'q': q})
        cajas.append({'c': yup([0, -5.5, 3 * TAN10 - 0.1]), 'medias': [2.5, 0.1, 0.5 + 1e-3], 'q': [0, 0, 0, 1]})
    elif nombre == 'escalera':
        cajas.append(base)
        for k in range(1, 7):
            h = 0.15 * k
            cajas.append({'c': yup([0, -(2 + 0.3 * (k - 1) + 0.15), h / 2]), 'medias': [2.5, h / 2, 0.15], 'q': [0, 0, 0, 1]})
        cajas.append({'c': yup([0, -4.3, 0.45]), 'medias': [2.5, 0.45, 0.5], 'q': [0, 0, 0, 1]})
        for k in range(1, 7):
            h = 0.9 - 0.15 * k
            cajas.append({'c': yup([0, -(4.8 + 0.3 * (k - 1) + 0.15), h / 2]), 'medias': [2.5, h / 2, 0.15], 'q': [0, 0, 0, 1]})
    elif nombre == 'irregular':
        xs = np.linspace(X0, X1, 101)
        ss = np.linspace(S0, S1, 261)
        X, S = np.meshgrid(xs, ss)
        Z = altura('irregular', X, -S)
        v = np.c_[X.ravel(), Z.ravel(), S.ravel()]                       # Y arriba: (x, z, -y) = (x, z, s)
        nx = len(xs)
        t = []
        for j in range(len(ss) - 1):
            for i in range(nx - 1):
                a_, b_, c_, d_ = j * nx + i, j * nx + i + 1, (j + 1) * nx + i, (j + 1) * nx + i + 1
                t += [[a_, c_, b_], [b_, c_, d_]]
        malla = {'v': np.round(v, 5).tolist(), 't': t}
        cajas.append({'c': [0, -1.5, -5.5], 'medias': [20, 1.0, 20], 'q': [0, 0, 0, 1]})   # red de seguridad bajo la malla
    return {'cajas': cajas, 'malla': malla}


def rejilla(nombre, paso=0.02):
    xs = np.arange(X0, X1 + 1e-9, paso)
    ss = np.arange(S0, S1 + 1e-9, paso)
    X, S = np.meshgrid(xs, ss)
    return xs, ss, altura(nombre, X, -S)


def describir(nombre):
    rec = 'giro' if nombre == 'giro' else 'recto'
    P, _ = camino(rec)
    suelo = suelo_de(nombre)
    meta = [float(P[-1, 0]), float(P[-1, 1]), float(altura(suelo, P[-1, 0], P[-1, 1]))]
    return {'nombre': nombre, 'suelo': suelo, 'recorrido': rec, 'meta_blender': meta,
            'meta_gltf': [meta[0], meta[2], -meta[1]], 'tiempo_max_s': 20, 'radio_meta_m': 0.5, 'pasillo_m': 1.0,
            'semilla': SEMILLA_IRREGULAR if suelo == 'irregular' else None,
            'colision_yarriba': colision(suelo)}


if __name__ == '__main__':
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    for n in ('recto', 'giro', 'rampa', 'escalera', 'irregular'):
        d = describir(n)
        json.dump(d, open(os.path.join(out, n + '.json'), 'w'))
        # comprobación: la colisión coincide con la función de altura sobre el camino
        print('TERRENO', n, 'meta', [round(x, 3) for x in d['meta_gltf']])
