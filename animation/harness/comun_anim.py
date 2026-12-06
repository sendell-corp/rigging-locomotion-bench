# Pista A (animación), lado Blender. Se usa DESPUÉS del guion del concursante en la misma sesión:
#   blender -b rig.blend -P anim_script.py -P <arnes>/medir.py -- <accion> <ficha.json> <salida_dir>
# Hace lo mismo para todos: quita restricciones, drivers y curvas que no sean de huesos (el brief pide hornear), elige la
# acción por nombre, lee la velocidad declarada y muestrea cada cuadro del ciclo (malla deformada y huesos).
import json
import os
import sys

import bpy
import numpy as np

FPS = 24


def args():
    return sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []


def objetos():
    arm = bpy.data.objects.get('rig')
    if arm is None or arm.type != 'ARMATURE':
        arm = next(o for o in bpy.data.objects if o.type == 'ARMATURE')
    body = bpy.data.objects.get('body')
    if body is None or body.type != 'MESH':
        body = next(o for o in bpy.data.objects if o.type == 'MESH' and any(m.type == 'ARMATURE' for m in o.modifiers))
    return arm, body


def preparar(nombre_accion):
    """Deja la armadura con SOLO la acción pedida, sin restricciones ni drivers. Devuelve (arm, body, act, info)."""
    arm, body = objetos()
    info = {'avisos': []}
    act = bpy.data.actions.get(nombre_accion)
    if act is None:
        cand = [a for a in bpy.data.actions if a.name.lower().startswith(nombre_accion.lower())]
        if cand:
            act = cand[0]
            info['avisos'].append(f'acción encontrada por prefijo: {act.name}')
    if act is None:
        raise RuntimeError(f'NO_ACTION: no existe la acción "{nombre_accion}" (hay: {[a.name for a in bpy.data.actions]})')
    n_cons = 0
    for pb in arm.pose.bones:
        for c in list(pb.constraints):
            pb.constraints.remove(c); n_cons += 1
    for c in list(arm.constraints):
        arm.constraints.remove(c); n_cons += 1
    if n_cons:
        info['avisos'].append(f'{n_cons} restricciones quitadas antes de medir (el brief pide hornearlas)')
    ad = arm.animation_data_create()
    for d in list(ad.drivers):
        ad.drivers.remove(d)
    for tr in list(ad.nla_tracks):
        ad.nla_tracks.remove(tr)
    ad.action = act
    otras = [fc for fc in act.fcurves if not fc.data_path.startswith('pose.bones')]
    if otras:
        info['avisos'].append(f'{len(otras)} curvas que no son de huesos ignoradas: {sorted(set(f.data_path for f in otras))[:6]}')
        for fc in otras:
            act.fcurves.remove(fc)
    # la malla y el objeto armadura quedan quietos: el arnés aplica la traslación
    if body.animation_data:
        body.animation_data.action = None
    arm.location = (0, 0, 0); arm.rotation_mode = 'XYZ'; arm.rotation_euler = (0, 0, 0); arm.scale = (1, 1, 1)
    if act.use_frame_range:
        f0, f1 = int(round(act.frame_start)), int(round(act.frame_end))
    else:
        f0, f1 = int(round(act.frame_range[0])), int(round(act.frame_range[1]))
        info['avisos'].append('la acción no fija use_frame_range; uso el rango de sus claves')
    v = act.get('speed_mps', None)
    info.update({'accion': act.name, 'f0': f0, 'f1': f1, 'velocidad_declarada': None if v is None else float(v),
                 'fps_escena': bpy.context.scene.render.fps / bpy.context.scene.render.fps_base})
    return arm, body, act, info


def huesos_reposo(arm):
    return {b.name: np.array(arm.matrix_world @ b.matrix_local) for b in arm.data.bones}


def muestrear(arm, body, f0, f1, ficha, max_cuadros=240):
    """Vértices deformados (T,V,3) en el espacio de la armadura quieta, cabezas/colas de huesos (T,B,3) y conjuntos
    de vértices de cada pie/mano según la ficha (peso > 0,5 a sus huesos de pie y altura de reposo < foot_zone_m)."""
    sc = bpy.context.scene
    frames = list(range(f0, f1 + 1))[:max_cuadros + 1]
    nombres = [b.name for b in arm.data.bones]
    nv = len(body.data.vertices)
    V0 = np.empty(nv * 3, np.float32); body.data.vertices.foreach_get('co', V0)
    Mb = np.array(body.matrix_world)
    V0 = V0.reshape(-1, 3) @ Mb[:3, :3].T + Mb[:3, 3]
    # pesos
    gi = {g.index: g.name for g in body.vertex_groups}
    W = {}
    for v in body.data.vertices:
        for g in v.groups:
            nm = gi.get(g.group)
            if nm is not None and g.weight > 0:
                W.setdefault(nm, np.zeros(nv, np.float32))[v.index] = g.weight
    tot = sum(W.values()) if W else np.ones(nv)
    tot = np.where(tot > 0, tot, 1)
    zona = float(ficha.get('foot_zone_m', 0.08))
    pies = {}
    grupos = dict(ficha.get('legs', {}))
    for k, h in ficha.get('hands', {}).items():
        grupos[k] = {'foot_bones': h['bones'], 'is_hand': True}
    # conjunto de cada pie: vértices bajos (z de reposo < foot_zone_m) asignados al grupo de pie más cercano por distancia
    # a los segmentos de sus huesos (reposo). Es geométrico a propósito: no depende de cómo pesó el rig cada vértice.
    Mw0 = arm.matrix_world
    segs = {}
    for k, g in grupos.items():
        segs[k] = [(np.array(Mw0 @ arm.data.bones[b].head_local), np.array(Mw0 @ arm.data.bones[b].tail_local))
                   for b in g['foot_bones'] if b in arm.data.bones]
    bajos = np.nonzero(V0[:, 2] < zona)[0]
    D = np.full((len(bajos), len(grupos)), np.inf)
    keys = list(grupos)
    for j, k in enumerate(keys):
        for h, t in segs[k]:
            d = t - h; L2 = max(float(d @ d), 1e-12)
            u = np.clip((V0[bajos] - h) @ d / L2, 0, 1)
            D[:, j] = np.minimum(D[:, j], np.linalg.norm(V0[bajos] - (h + u[:, None] * d), axis=1))
    lim = 0.25 * float(ficha['size_m']['height'])
    near = D.argmin(1) if len(keys) else np.zeros(0, int)
    for j, k in enumerate(keys):
        sel = bajos[(near == j) & (D[:, j] < lim)]
        if len(sel) < 8:
            w = sum((W.get(b, 0) for b in grupos[k]['foot_bones']), np.zeros(nv, np.float32)) / tot
            sel = np.argsort(-(w - 10 * (V0[:, 2] >= zona)))[:8]
        pies[k] = sel
    Vt = np.empty((len(frames), nv, 3), np.float32)
    H = np.empty((len(frames), len(nombres), 3), np.float32)
    Tl = np.empty((len(frames), len(nombres), 3), np.float32)
    Mw = np.array(arm.matrix_world)
    buf = np.empty(nv * 3, np.float32)
    for i, f in enumerate(frames):
        sc.frame_set(f)
        dg = bpy.context.evaluated_depsgraph_get()
        e = body.evaluated_get(dg)
        me = e.to_mesh()
        me.vertices.foreach_get('co', buf)
        M = np.array(e.matrix_world)
        Vt[i] = buf.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]
        e.to_mesh_clear()
        for j, nm in enumerate(nombres):
            pb = arm.pose.bones[nm]
            H[i, j] = (Mw @ np.r_[np.array(pb.head), 1])[:3]
            Tl[i, j] = (Mw @ np.r_[np.array(pb.tail), 1])[:3]
    return {'V0': V0, 'V': Vt, 'H': H, 'T': Tl, 'nombres': nombres, 'frames': np.array(frames),
            'pies': {k: v for k, v in pies.items()}, 'tris': tris(body)}


def tris(body):
    me = body.data
    me.calc_loop_triangles()
    t = np.empty(len(me.loop_triangles) * 3, np.int32)
    me.loop_triangles.foreach_get('vertices', t)
    return t.reshape(-1, 3)


def reposo_cambiado(arm, ref_json):
    """Compara el reposo de los huesos con el del rig fijo (info.json): el brief prohíbe tocar el rig."""
    if not ref_json or not os.path.exists(ref_json):
        return None
    ref = {b['name']: b for b in json.load(open(ref_json))['bones']}
    dmax, faltan = 0.0, []
    for b in arm.data.bones:
        r = ref.get(b.name)
        if r is None:
            faltan.append(b.name); continue
        h = np.array(arm.matrix_world @ b.head_local); t = np.array(arm.matrix_world @ b.tail_local)
        dmax = max(dmax, float(np.linalg.norm(h - r['head'])), float(np.linalg.norm(t - r['tail'])))
    return {'max_desplazamiento_m': round(dmax, 4), 'huesos_nuevos': faltan,
            'huesos_borrados': [n for n in ref if n not in arm.data.bones]}
