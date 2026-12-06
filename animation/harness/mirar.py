# Pista A, herramienta MIRAR: hoja de contactos de la animación actual (después del guion del concursante).
# blender -b rig.blend -P anim_script.py -P mirar.py -- <accion> <ficha.json> <salida_dir> [info_rig.json] [--huesos] [--cuadros 1,5,9]
# Fila 1-2: vista lateral fija (ortográfica, desde la izquierda de la criatura, +X) con la criatura avanzando a la
# velocidad declarada sobre una cuadrícula de 25 cm. Fila 3-4: vista 3/4 delantera que sigue a la criatura.
# Render: Cycles en CPU (4 hilos, sin GPU), arcilla gris, 10 cuadros repartidos por el ciclo. También escribe las métricas.
import json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bpy
import numpy as np
from mathutils import Vector, Matrix
import comun_anim as ca
from medir import medir_accion

a = ca.args()
pos = [x for x in a if not x.startswith('--')]
accion, ficha_p, out = pos[0], pos[1], os.path.abspath(pos[2])
info_p = pos[3] if len(pos) > 3 and pos[3].endswith('.json') else None
huesos = '--huesos' in a
cuadros_pedidos = None
if '--cuadros' in a:
    cuadros_pedidos = [int(x) for x in a[a.index('--cuadros') + 1].split(',') if x.strip()]
os.makedirs(out, exist_ok=True)
r = medir_accion(accion, ficha_p, out, info_p)
if 'error' in r:
    sys.exit(0)
ficha = json.load(open(ficha_p, encoding='utf-8'))
arm, body = ca.objetos()
act = arm.animation_data.action
f0, f1 = r['f0'], r['f1']
v = 0.0 if accion == 'attack' else float(r.get('velocidad_declarada_ms') or 0.0)
sc = bpy.context.scene
Hgt = ficha['size_m']['height']; Lng = ficha['size_m']['length_y']
N = f1 - f0
cuadros = cuadros_pedidos or [int(round(f0 + i * N / 10)) for i in range(10)]
cuadros = cuadros[:10]
# ---------------------------------------------------------------- escena
for o in list(sc.objects):
    if o not in (arm, body) and o.parent not in (arm,):
        bpy.data.objects.remove(o)
clay = bpy.data.materials.new('clay'); clay.use_nodes = True
bs = clay.node_tree.nodes['Principled BSDF']; bs.inputs['Base Color'].default_value = (0.75, 0.72, 0.68, 1); bs.inputs['Roughness'].default_value = 0.55
body.data.materials.clear(); body.data.materials.append(clay)
bpy.ops.mesh.primitive_plane_add(size=80, location=(0, 0, 0)); suelo = bpy.context.object
gm = bpy.data.materials.new('grid'); gm.use_nodes = True; nt = gm.node_tree
ck = nt.nodes.new('ShaderNodeTexChecker'); ck.inputs['Scale'].default_value = 80 / 0.25 / 2 * 2 / 2
ck.inputs['Color1'].default_value = (0.32, 0.36, 0.42, 1); ck.inputs['Color2'].default_value = (0.55, 0.6, 0.66, 1)
tc = nt.nodes.new('ShaderNodeTexCoord'); mp = nt.nodes.new('ShaderNodeMapping'); mp.inputs['Scale'].default_value = (4, 4, 4)
nt.links.new(tc.outputs['Object'], mp.inputs['Vector']); nt.links.new(mp.outputs['Vector'], ck.inputs['Vector'])
ck.inputs['Scale'].default_value = 1.0   # Object coords * 4 -> cuadros de 0,25 m
nt.links.new(ck.outputs['Color'], nt.nodes['Principled BSDF'].inputs['Base Color'])
suelo.data.materials.append(gm)
if huesos:
    rojo = bpy.data.materials.new('bone'); rojo.use_nodes = True
    e = rojo.node_tree.nodes.new('ShaderNodeEmission'); e.inputs['Color'].default_value = (1, 0.1, 0.05, 1); e.inputs['Strength'].default_value = 2
    rojo.node_tree.links.new(e.outputs[0], rojo.node_tree.nodes['Material Output'].inputs['Surface'])
    arm.data.pose_position = 'REST'; bpy.context.view_layer.update()
    for b in arm.data.bones:
        if b.length < 1e-4:
            continue
        bpy.ops.mesh.primitive_cylinder_add(vertices=6, radius=Hgt * 0.006, depth=1, location=(0, 0, 0))
        cy = bpy.context.object; cy.data.materials.append(rojo)
        cy.show_in_front = True
        h, t = arm.matrix_world @ b.head_local, arm.matrix_world @ b.tail_local
        d = t - h
        rot = Vector((0, 0, 1)).rotation_difference(d).to_matrix().to_4x4()
        M = Matrix.Translation((h + t) / 2) @ rot @ Matrix.Diagonal((1, 1, d.length, 1))
        cy.parent = arm; cy.parent_type = 'BONE'; cy.parent_bone = b.name
        bpy.context.view_layer.update()
        cy.matrix_world = M
        cy.visible_shadow = False
    arm.data.pose_position = 'POSE'; bpy.context.view_layer.update()
sol = bpy.data.objects.new('sun', bpy.data.lights.new('sun', 'SUN')); sc.collection.objects.link(sol)
sol.data.energy = 3.5; sol.data.angle = math.radians(8); sol.rotation_euler = (math.radians(50), math.radians(10), math.radians(-35))
sc.world = bpy.data.worlds.new('w'); sc.world.use_nodes = True
sc.world.node_tree.nodes['Background'].inputs['Color'].default_value = (0.8, 0.82, 0.86, 1)
sc.world.node_tree.nodes['Background'].inputs['Strength'].default_value = 0.6
sc.render.engine = 'CYCLES'; sc.cycles.device = 'CPU'; sc.cycles.samples = 12; sc.cycles.use_denoising = True
try:
    sc.cycles.denoiser = 'OPENIMAGEDENOISE'
except Exception:
    pass
sc.render.threads_mode = 'FIXED'; sc.render.threads = 4
sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = 360, 270, 100
sc.render.film_transparent = False
sc.view_settings.view_transform = 'Standard'
sc.render.use_stamp = True
for k in ('use_stamp_date', 'use_stamp_time', 'use_stamp_render_time', 'use_stamp_frame', 'use_stamp_frame_range',
          'use_stamp_memory', 'use_stamp_hostname', 'use_stamp_camera', 'use_stamp_lens', 'use_stamp_scene',
          'use_stamp_marker', 'use_stamp_filename', 'use_stamp_sequencer_strip', 'use_stamp_note'):
    if hasattr(sc.render, k):
        setattr(sc.render, k, False)
sc.render.use_stamp_note = True; sc.render.stamp_font_size = 14
cam = bpy.data.objects.new('cam', bpy.data.cameras.new('cam')); sc.collection.objects.link(cam); sc.camera = cam
recorrido = v * N / 24
yc = -recorrido / 2
tmp = os.path.join(out, '_tiles'); os.makedirs(tmp, exist_ok=True)
tiles = []
for vista in ('side', 'threequarter'):
    for f in cuadros:
        sc.frame_set(f)
        dy = -v * (f - f0) / 24
        arm.location = (0, dy, 0)
        if vista == 'side':
            cam.data.type = 'ORTHO'; cam.data.ortho_scale = max(Lng + recorrido, Hgt * 1.33) * 1.15
            cam.location = (12, yc, Hgt * 0.45 + 12 * math.tan(math.radians(12))); cam.rotation_euler = (math.radians(78), 0, math.pi / 2)
        else:
            cam.data.type = 'PERSP'; cam.data.lens = 35
            d = max(Lng, Hgt) * 2.3
            tgt = Vector((0, dy, Hgt * 0.4))
            cam.location = tgt + Vector((d * 0.62, -d * 0.62, d * 0.42))
            cam.rotation_euler = (tgt - cam.location).to_track_quat('-Z', 'Y').to_euler()
        sc.render.stamp_note_text = f'{accion} {vista} f{f}'
        sc.render.filepath = os.path.join(tmp, f'{vista}_{f:04d}.png')
        bpy.ops.render.render(write_still=True)
        tiles.append(sc.render.filepath)
arm.location = (0, 0, 0)
# ---------------------------------------------------------------- montar hoja 5 columnas x 4 filas
W_, H_ = 360, 270
cols = 5
filas = math.ceil(len(tiles) / cols)
hoja = np.ones((filas * H_, cols * W_, 4), np.float32)
for i, p in enumerate(tiles):
    im = bpy.data.images.load(p)
    px = np.array(im.pixels[:], np.float32).reshape(H_, W_, 4)
    rr, cc = divmod(i, cols)
    y0 = (filas - 1 - rr) * H_          # las imágenes de Blender empiezan abajo
    hoja[y0:y0 + H_, cc * W_:(cc + 1) * W_] = px
    bpy.data.images.remove(im)
img = bpy.data.images.new('hoja', cols * W_, filas * H_, alpha=True)
img.pixels.foreach_set(hoja.ravel())
img.filepath_raw = os.path.join(out, f'{accion}_sheet.png'); img.file_format = 'PNG'; img.save()
for p in tiles:
    os.remove(p)
os.rmdir(tmp)
print('LOOK OK', img.filepath_raw)
