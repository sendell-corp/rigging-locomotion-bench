# Concursante R, Mesh2Motion (paso 1 de 3, v2): coloca la plantilla de Mesh2Motion («human» o «horse») sobre la malla con
# los MARCADORES PUESTOS A MANO (m2m/marcadores_a_mano.json, protocolo §4.4), sin mirar el rig de referencia (en el piloto
# se usaban las articulaciones del rig del artista: cota superior). Los huesos sin marcador siguen a su antecesor marcado con
# la misma rotación y escala que el segmento que lo precede (como al mover un hueso en el editor de Mesh2Motion).
# blender -b -P m2m_ajustar_v2.py -- <malla.glb> <skeleton.glb> <marcadores.json> <id_malla> <vistas.json> <human|horse> <salida.json>
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bpy  # noqa: E402
import numpy as np  # noqa: E402

import bcomun as bc  # noqa: E402

malla_p, plantilla_p, marc_p, mid, vistas_p, tipo, out = bc.args()[:7]
bc.importar(malla_p)
mo = [o for o in bpy.data.objects if o.type == 'MESH'][0]
mo.data.calc_loop_triangles()
V = np.array([mo.matrix_world @ v.co for v in mo.data.vertices])
F = np.array([t.vertices[:] for t in mo.data.loop_triangles])
bpy.ops.import_scene.gltf(filepath=plantilla_p)
tpl = [o for o in bpy.data.objects if o.type == 'ARMATURE'][0]
Mw = np.array(tpl.matrix_world)
T = {b.name: (Mw @ np.append(np.array(b.head_local), 1))[:3] for b in tpl.data.bones}
padre = {b.name: (b.parent.name if b.parent else None) for b in tpl.data.bones}
orden = [b.name for b in tpl.data.bones]

vis = json.load(open(vistas_p, encoding='utf-8'))
fr, la = vis['frente'], vis['lado']
marc = json.load(open(marc_p, encoding='utf-8'))['marcas'][mid]


def px_frente(u, v):
    return fr['u0'] + u * fr['m_por_px'], fr['z1'] - v * fr['m_por_px']


def px_lado(u, v=None):
    y = la['u0'] + u * la['m_por_px']
    return y, (la['z1'] - v * la['m_por_px']) if v is not None else None


P = {}
if tipo == 'human':
    canon = {}
    for k, m in marc.items():
        x, z = px_frente(*m['frente'])
        y, _ = px_lado(m['lado_u'])
        canon[k] = np.array([x, y, z])
    mapa = {'pelvis': 'pelvis', 'spine_01': 'spine', 'spine_03': 'chest', 'neck_01': 'neck', 'head': 'head'}
    for s, S in (('l', 'L'), ('r', 'R')):
        mapa.update({f'upperarm_{s}': f'upper_arm_{S}', f'lowerarm_{s}': f'forearm_{S}', f'hand_{s}': f'hand_{S}',
                     f'thigh_{s}': f'thigh_{S}', f'calf_{s}': f'shin_{S}', f'foot_{s}': f'foot_{S}'})
    P['root'] = np.array([canon['pelvis'][0], canon['pelvis'][1], 0.0])
    for t, l in mapa.items():
        P[t] = canon[l].copy()
    P['spine_02'] = 0.5 * (canon['spine'] + canon['chest'])
    for s, S in (('l', 'L'), ('r', 'R')):
        if f'dedos_{S}' in canon:
            P[f'middle_01_{s}'] = canon[f'dedos_{S}']
    for s, S in (('l', 'L'), ('r', 'R')):
        c = canon['chest'] + 0.7 * (canon['neck'] - canon['chest'])
        c[0] = canon['chest'][0] + 0.15 * (canon[f'upper_arm_{S}'][0] - canon['chest'][0])
        P[f'clavicle_{s}'] = c
else:
    for k, m in marc.items():
        y, z = px_lado(*m['lado'])
        x, _ = px_frente(m['frente_u'], 0)
        P[k] = np.array([x, y, z])
    P['root'] = np.array([0.0, P['hips'][1], 0.0])


def alinear(a, b):
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    v, c = np.cross(a, b), float(a @ b)
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3) if c > 0 else -np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


marcados = set(P)
for n in orden:
    if n in P:
        continue
    a = padre[n]
    while a not in marcados:
        a = padre[a]
    pa = padre[a]
    while pa is not None and pa not in marcados:
        pa = padre[pa]
    if pa is None or np.linalg.norm(T[a] - T[pa]) < 1e-6:
        R, s = np.eye(3), 1.0
    else:
        R = alinear(T[a] - T[pa], P[a] - P[pa])
        s = np.linalg.norm(P[a] - P[pa]) / np.linalg.norm(T[a] - T[pa])
    P[n] = P[a] + s * R @ (T[n] - T[a])

huesos = [{'nombre': n, 'padre': padre[n], 'pos': bc.a_yarriba(P[n])} for n in orden]
bc.guardar_json(out, {'huesos': huesos, 'posiciones': bc.a_yarriba(V).astype(np.float32).ravel(), 'indices': F.ravel(),
                      'plantilla': tipo, 'protocolo': 'marcadores a mano (m2m/marcadores_a_mano.json), sin el rig de referencia',
                      'marcados': sorted(marcados)})
print('M2M AJUSTE V2 OK', mid, tipo, len(huesos), 'huesos', len(marcados), 'marcados', len(V), 'vertices')
