# Concursante R2, Mesh2Motion (paso 3 de 3): arma el GLB (malla de entrada + esqueleto ajustado + pesos de Mesh2Motion).
# blender -b -P m2m_construir.py -- <malla.glb> <ajuste.json> <pesos.json> <rig.glb>
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bpy  # noqa: E402
import numpy as np  # noqa: E402
from mathutils import Vector  # noqa: E402

import bcomun as bc  # noqa: E402

malla_p, ajuste_p, pesos_p, out = bc.args()[:4]
aj = json.load(open(ajuste_p, encoding='utf-8'))
pe = json.load(open(pesos_p, encoding='utf-8'))
vivos = set(pe['huesos'])   # la variante de mano quita huesos
aj['huesos'] = [h for h in aj['huesos'] if h['nombre'] in vivos]
bc.importar(malla_p)
m = [o for o in bpy.data.objects if o.type == 'MESH'][0]
pos = np.array(aj['posiciones']).reshape(-1, 3)
Vm = np.array([v.co for v in m.data.vertices])
Vm = (np.c_[Vm, np.ones(len(Vm))] @ np.array(m.matrix_world).T)[:, :3]
yup = bc.a_yarriba(Vm)
assert len(yup) == len(pos), (len(yup), len(pos))
assert np.abs(yup - pos).max() < 1e-4   # mismo orden de vértices que la malla de entrada

arm_d = bpy.data.armatures.new('m2m')
arm = bpy.data.objects.new('m2m', arm_d)
bpy.context.scene.collection.objects.link(arm)
bpy.context.view_layer.objects.active = arm
bpy.ops.object.mode_set(mode='EDIT')
P = {h['nombre']: np.array(h['pos']) for h in aj['huesos']}
hijos = {}
for h in aj['huesos']:
    hijos.setdefault(h['padre'], []).append(h['nombre'])
def zup(p):
    return Vector((p[0], -p[2], p[1]))
eb = {}
for h in aj['huesos']:
    b = arm_d.edit_bones.new(h['nombre'])
    b.head = zup(P[h['nombre']])
    hs = hijos.get(h['nombre'], [])
    if hs:
        tail = np.mean([P[c] for c in hs], axis=0)
    elif h['padre']:
        tail = P[h['nombre']] + 0.5 * (P[h['nombre']] - P[h['padre']])
    else:
        tail = P[h['nombre']] + np.array([0, 0.1, 0])
    if np.linalg.norm(tail - P[h['nombre']]) < 1e-4:
        tail = P[h['nombre']] + np.array([0, 0.02, 0])
    b.tail = zup(tail)
    eb[h['nombre']] = b
for h in aj['huesos']:
    if h['padre']:
        eb[h['nombre']].parent = eb[h['padre']]
bpy.ops.object.mode_set(mode='OBJECT')

idx = np.array(pe['indices']).reshape(-1, 4)
w = np.array(pe['pesos']).reshape(-1, 4)
grupos = {n: m.vertex_groups.new(name=n) for n in pe['huesos']}
for i in range(len(idx)):
    for k in range(4):
        if w[i, k] > 0:
            grupos[pe['huesos'][idx[i, k]]].add([i], float(w[i, k]), 'ADD')
m.parent = arm
md = m.modifiers.new('Armature', 'ARMATURE')
md.object = arm
bpy.ops.object.select_all(action='DESELECT')
arm.select_set(True)
m.select_set(True)
bpy.ops.export_scene.gltf(filepath=out, export_format='GLB', use_selection=True, export_animations=False, export_skins=True)
print('M2M CONSTRUIR OK', out)
