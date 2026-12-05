# Etapa 0 (v2): prepara una malla del conjunto de prueba. Blender 4.2.0 sin interfaz.
#   blender -b -P preparar_v2.py -- <fuente> <dir_salida> <ficha_base.json>
# La ficha base trae: id, categoria, altura_m (0 = no reescalar), quitar (nombres de objetos a quitar), accion (clip de
# caminar del artista, opcional), reparentar ({hueso: nuevo_padre}), subdividir (niveles), brazos_extra (bool),
# pies, raiz, limites, masa_kg, extremidades, mapa (nombres para los defectos sembrados).
# Salidas: malla.glb (sin piel), y si hay rig: rig_ref.glb (sin animaciones), ref.npz (instantánea), clip_artista.npz;
# ficha.json (la base + vértices, triángulos y altura medidos). Convención: Z arriba, mira a -Y, pies en z = 0, centrado en x/y.
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bmesh  # noqa: E402
import bpy  # noqa: E402
import numpy as np  # noqa: E402
from mathutils import Matrix, Vector  # noqa: E402

import bcomun as bc  # noqa: E402

src, out, ficha_p = bc.args()[:3]
os.makedirs(out, exist_ok=True)
FB = json.load(open(ficha_p, encoding='utf-8'))


def cargar():
    if src.endswith('.blend'):
        bpy.ops.wm.open_mainfile(filepath=src)
        bpy.context.scene.render.fps = bpy.context.scene.render.fps   # sin cambios
    else:
        bc.importar(src)
    for o in list(bpy.data.objects):
        if o.type not in ('MESH', 'ARMATURE') or any(q.lower() in o.name.lower() for q in FB.get('quitar', [])):
            bpy.data.objects.remove(o)
    arm, piel = bc.armadura_y_mallas()
    mallas = piel if arm else [o for o in bpy.data.objects if o.type == 'MESH']
    for o in list(bpy.data.objects):
        if o.type == 'MESH' and o not in mallas:
            bpy.data.objects.remove(o)
    return arm, mallas


def caja(mallas):
    dg = bpy.context.evaluated_depsgraph_get()
    P = []
    for m in mallas:
        e = m.evaluated_get(dg)
        me = e.to_mesh()
        P.append(np.array([e.matrix_world @ v.co for v in me.vertices]))
        e.to_mesh_clear()
    P = np.concatenate(P)
    return P.min(0), P.max(0)


def transformacion(arm, mallas):
    """Similitud que deja la malla (pose de reposo) con los pies en z = 0, centrada en x/y y con la altura pedida."""
    if arm:
        if arm.animation_data:
            arm.animation_data.action = None
        for p in arm.pose.bones:
            p.matrix_basis.identity()
        bpy.context.view_layer.update()
    lo, hi = caja(mallas)
    alto = hi[2] - lo[2]
    s = FB['altura_m'] / alto if FB.get('altura_m') else 1.0
    c = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]])
    giro = Matrix.Rotation(np.radians(FB.get('girar_z_grados', 0)), 4, 'Z')
    return giro @ Matrix.Diagonal((s, s, s, 1)) @ Matrix.Translation(Vector(-c))


arm, mallas = cargar()
T = transformacion(arm, mallas)
raiz_obj = arm if arm else None
if arm:
    for m in mallas:
        if m.parent is not arm:
            mw = m.matrix_world.copy()
            m.parent = arm
            m.matrix_world = mw
    arm.matrix_world = T @ arm.matrix_world
else:
    for m in mallas:
        m.matrix_world = T @ m.matrix_world
bpy.context.view_layer.update()

# 1) el clip del artista, muestreado a 30 cuadros/s con las restricciones evaluadas (antes de tocar el rig)
info_clip = None
if arm and FB.get('accion'):
    acts = {a.name: a for a in bpy.data.actions}
    act = next(a for n, a in acts.items() if n == FB['accion'] or n.startswith(FB['accion']))
    arm.animation_data_create()
    arm.animation_data.action = act
    sc = bpy.context.scene
    fps = sc.render.fps / sc.render.fps_base
    f0, f1 = FB.get('accion_rango') or act.frame_range   # rango del ciclo si la acción trae cuadros quietos al final
    dur = (f1 - f0) / fps
    n = int(round(dur * 30))
    nombres = [b.name for b in arm.data.bones]
    Mw = np.array(arm.matrix_world)
    reposo = np.array([Mw @ np.array(b.matrix_local) for b in arm.data.bones])
    poses = []
    for k in range(n + 1):
        t = f0 + k / 30 * fps
        sc.frame_set(int(np.floor(t)), subframe=float(t - np.floor(t)))
        poses.append([Mw @ np.array(arm.pose.bones[nm].matrix) for nm in nombres])
    np.savez(os.path.join(out, 'clip_artista.npz'), nombres=np.array(nombres), reposo=reposo, poses=np.array(poses),
             fps=30.0, accion=act.name, duracion=dur)
    info_clip = {'accion': act.name, 'cuadros': n + 1, 'duracion_s': dur, 'fps_origen': fps}
    arm.animation_data.action = None
    for p in arm.pose.bones:
        p.matrix_basis.identity()
    sc.frame_set(0)

# 2) aplicar la transformación (sin animaciones ya), quitar restricciones y reparentar controladores de IK
for a in list(bpy.data.actions):
    bpy.data.actions.remove(a)
bpy.ops.object.select_all(action='DESELECT')
for o in ([arm] if arm else []) + mallas:
    o.select_set(True)
bpy.context.view_layer.objects.active = arm or mallas[0]
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
if arm:
    for p in arm.pose.bones:
        for c in list(p.constraints):
            p.constraints.remove(c)
    if FB.get('reparentar'):
        bpy.context.view_layer.objects.active = arm
        bpy.ops.object.mode_set(mode='EDIT')
        for h, padre in FB['reparentar'].items():
            arm.data.edit_bones[h].parent = arm.data.edit_bones[padre]
        bpy.ops.object.mode_set(mode='OBJECT')

# 3) subdividir mallas muy bajas (los pesos se interpolan con la subdivisión)
if FB.get('subdividir'):
    for m in mallas:
        bpy.context.view_layer.objects.active = m
        md = m.modifiers.new('sub', 'SUBSURF')
        md.levels = FB['subdividir']
        md.subdivision_type = 'SIMPLE' if FB.get('subdividir_simple') else 'CATMULL_CLARK'
        while m.modifiers[0].name != 'sub':
            bpy.ops.object.modifier_move_up(modifier='sub')
        bpy.ops.object.modifier_apply(modifier='sub')

# 4) variante de cuatro brazos (monstruo público): se duplica cada brazo (del brazo superior a los dedos) más abajo
if FB.get('brazos_extra') and arm:
    be = FB['brazos_extra']
    bpy.context.view_layer.objects.active = arm
    bpy.ops.object.mode_set(mode='EDIT')
    ebs = arm.data.edit_bones
    nuevos = {}
    for lado, signo in (('l', 1), ('r', -1)):
        base = ebs[be['brazo'] % lado]
        cadena = [base] + list(base.children_recursive)
        off = Vector((-signo * be['adentro_m'], 0, -be['abajo_m']))
        # el personaje mira a -Y; la izquierda del personaje es +X en Blender
        if base.head.x < 0:
            off.x = be['adentro_m']
        mapa = {}
        for b in cadena:
            nb = ebs.new(b.name + '.b')
            nb.head, nb.tail, nb.roll = b.head + off, b.tail + off, b.roll
            mapa[b.name] = nb
            nuevos[b.name] = nb.name
        for b in cadena:
            mapa[b.name].parent = mapa[b.parent.name] if b.parent.name in mapa else ebs[be['padre']]
    bpy.ops.object.mode_set(mode='OBJECT')
    for m in mallas:
        gi = {g.name: g.index for g in m.vertex_groups}
        for viejo, nuevo in nuevos.items():
            if nuevo not in gi:
                gi[nuevo] = m.vertex_groups.new(name=nuevo).index
        bm = bmesh.new()
        bm.from_mesh(m.data)
        dl = bm.verts.layers.deform.active
        idx_brazo = {gi[n] for n in nuevos if n in gi}
        sel = set()
        for v in bm.verts:
            if sum(w for g, w in v[dl].items() if g in idx_brazo) > 0.5:
                sel.add(v)
        caras = [f for f in bm.faces if all(v in sel for v in f.verts)]
        r = bmesh.ops.duplicate(bm, geom=caras)
        vmap = r['vert_map']
        nuevos_v = {g for g in r['geom'] if isinstance(g, bmesh.types.BMVert)}
        for v_old, v_new in list(vmap.items()):
            # vert_map va en los dos sentidos: solo se tratan los pares viejo → nuevo
            if not isinstance(v_old, bmesh.types.BMVert) or v_old in nuevos_v or v_new not in nuevos_v:
                continue
            co = v_old.co.copy()
            lado_izq = (m.matrix_world @ co).x > 0
            dx = -be['adentro_m'] if lado_izq else be['adentro_m']
            v_new.co = co + Vector((dx, 0, -be['abajo_m']))
            d = {}
            for g, w in v_old[dl].items():
                nombre = m.vertex_groups[g].name
                d[gi[nuevos[nombre]] if nombre in nuevos else g] = w
            v_new[dl].clear()
            for g, w in d.items():
                v_new[dl][g] = w
        bm.to_mesh(m.data)
        bm.free()
        m.data.update()

bpy.context.view_layer.update()
lo, hi = caja(mallas)


def exportar(path, objs):
    bpy.ops.object.select_all(action='DESELECT')
    for o in objs:
        o.select_set(True)
    bpy.ops.export_scene.gltf(filepath=path, export_format='GLB', use_selection=True, export_animations=False,
                              export_skins=True, export_morph=False)


ficha = dict(FB)
if arm:
    f = bc.foto(arm, mallas)
    np.savez(os.path.join(out, 'ref.npz'), **{k: np.array(v) for k, v in f.items()})
    exportar(os.path.join(out, 'rig_ref.glb'), [arm] + mallas)
    ficha['huesos_ref'] = len(f['nombres'])
# malla sola: una sola malla, sin grupos, sin modificadores, sin padre
for m in mallas:
    mw = m.matrix_world.copy()
    m.parent = None
    m.matrix_world = mw
    for md in list(m.modifiers):
        m.modifiers.remove(md)
    m.vertex_groups.clear()
if arm:
    bpy.data.objects.remove(arm)
bpy.ops.object.select_all(action='DESELECT')
for m in mallas:
    m.select_set(True)
bpy.context.view_layer.objects.active = mallas[0]
if len(mallas) > 1:
    bpy.ops.object.join()
m = bpy.context.view_layer.objects.active
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
if FB.get('malla_soldar'):
    # malla de entrada sin materiales y con sombreado suave: el exportador glTF no parte los vértices por material ni
    # por normales planas (el caballo low-poly salía como 23.040 vértices sueltos en vez de 5.762 soldados)
    m.data.materials.clear()
    bpy.ops.object.shade_smooth()
me = m.data
me.calc_loop_triangles()
V = np.array([v.co for v in me.vertices])
F = np.array([t.vertices[:] for t in me.loop_triangles])
if not arm:
    np.savez(os.path.join(out, 'ref.npz'), V=V, F=F, nombres=np.array([], dtype=str), padres=np.zeros(0, int),
             cabeza=np.zeros((0, 3)), cola=np.zeros((0, 3)), reposo=np.zeros((0, 4, 4)), W=np.zeros((len(V), 0)))
exportar(os.path.join(out, 'malla.glb'), [m])
ficha.update({'altura_medida_m': round(float(hi[2] - lo[2]), 4), 'vertices': int(len(V)), 'triangulos': int(len(F)),
              'arriba': '+Y (glTF)', 'delante': '+Z (glTF)', 'clip_artista': info_clip, 'tiene_rig_ref': bool(arm)})
bc.guardar_json(os.path.join(out, 'ficha.json'), ficha)
print('PREPARAR_V2 OK', FB['id'], 'alto', round(float(hi[2] - lo[2]), 3), 'vertices', len(V), 'rig', bool(arm), info_clip)
