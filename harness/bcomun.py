# Arnés del banco rigging/locomoción (piloto 4/12/2026). Utilidades comunes dentro de Blender (4.2, sin interfaz).
# Convención interna: espacio de Blender (Z arriba, metros, el personaje mira a -Y). Lo que va a Jolt se pasa a Y arriba.
import json
import sys

import bpy
import numpy as np


def args():
    """Argumentos tras «--» en la línea de Blender."""
    a = sys.argv
    return a[a.index('--') + 1:] if '--' in a else []


def limpiar():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def importar(path):
    limpiar()
    low = path.lower()
    if low.endswith('.glb') or low.endswith('.gltf'):
        bpy.ops.import_scene.gltf(filepath=path)
    elif low.endswith('.fbx'):
        bpy.ops.import_scene.fbx(filepath=path)
    elif low.endswith('.blend'):
        bpy.ops.wm.open_mainfile(filepath=path)
    else:
        raise SystemExit('formato no admitido: ' + path)
    bpy.context.view_layer.update()


def armadura_y_mallas():
    arms = [o for o in bpy.data.objects if o.type == 'ARMATURE']
    mallas = [o for o in bpy.data.objects if o.type == 'MESH']
    if not arms:
        return None, mallas
    # la armadura con más huesos; las mallas que la usan en un modificador o son hijas con grupos de vértices
    arm = max(arms, key=lambda o: len(o.data.bones))
    piel = [m for m in mallas if any(md.type == 'ARMATURE' and md.object == arm for md in m.modifiers)]
    return arm, piel


def foto(arm, piel):
    """Instantánea del rig en reposo: vértices (mundo), triángulos, huesos (nombre, padre, cabeza/cola mundo, matriz de
    reposo mundo) y la matriz de pesos densa V×B (solo grupos que son huesos)."""
    nombres = [b.name for b in arm.data.bones]
    idx = {n: i for i, n in enumerate(nombres)}
    padres = [idx[b.parent.name] if b.parent else -1 for b in arm.data.bones]
    Mw = np.array(arm.matrix_world)
    reposo = np.array([Mw @ np.array(b.matrix_local) for b in arm.data.bones])
    cabeza = np.array([(Mw @ np.append(np.array(b.head_local), 1))[:3] for b in arm.data.bones])
    cola = np.array([(Mw @ np.append(np.array(b.tail_local), 1))[:3] for b in arm.data.bones])
    V, F, W = [], [], []
    base = 0
    for m in piel:
        me = m.data
        Mm = np.array(m.matrix_world)
        co = np.array([v.co for v in me.vertices], dtype=np.float64)
        co = (np.c_[co, np.ones(len(co))] @ Mm.T)[:, :3]
        me.calc_loop_triangles()
        tri = np.array([t.vertices[:] for t in me.loop_triangles], dtype=np.int64) + base
        w = np.zeros((len(co), len(nombres)))
        gmap = {g.index: idx.get(g.name, -1) for g in m.vertex_groups}
        for v in me.vertices:
            for g in v.groups:
                j = gmap.get(g.group, -1)
                if j >= 0 and g.weight > 0:
                    w[v.index, j] += g.weight
        V.append(co), F.append(tri), W.append(w)
        base += len(co)
    return dict(nombres=nombres, padres=np.array(padres), reposo=reposo, cabeza=cabeza, cola=cola,
                V=np.concatenate(V), F=np.concatenate(F), W=np.concatenate(W))


def a_yarriba(p):
    """Blender (x, y, z) → glTF/Jolt (x, z, -y)."""
    p = np.asarray(p)
    return np.stack([p[..., 0], p[..., 2], -p[..., 1]], -1)


C4 = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])


def mat_yarriba(M):
    return C4 @ M @ np.linalg.inv(C4)


def guardar_json(path, obj):
    def conv(o):
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, (np.floating,)):
            return float(o)
        if isinstance(o, (np.integer,)):
            return int(o)
        if isinstance(o, np.bool_):
            return bool(o)
        raise TypeError(type(o))
    import os
    if os.path.dirname(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(obj, f, ensure_ascii=False, indent=1, default=conv)
