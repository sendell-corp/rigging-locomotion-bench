# Pista A: clip de evidencia (Eevee, 1280x720, 24 fps, GPU) de una acción, después del guion del concursante.
# blender -b rig.blend -P anim_script.py -P clip_anim.py -- <accion> <ficha.json> <salida.mp4> <etiqueta>
# Misma cámara y luz por criatura. Caminar/correr: 5 s, el ciclo se repite (tira NLA) y la armadura avanza a la velocidad
# declarada; la cámara la acompaña, así que la cuadrícula de 25 cm pasa y el deslizamiento se ve. Atacar: el ciclo 2 veces.
import json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bpy
from mathutils import Vector
import comun_anim as ca

a = ca.args()
accion, ficha_p, out, etiqueta = a[0], a[1], os.path.abspath(a[2]), a[3]
ficha = json.load(open(ficha_p, encoding='utf-8'))
arm, body, act, info = ca.preparar(accion)
f0, f1 = info['f0'], info['f1']
N = max(f1 - f0, 1)
v = 0.0 if accion == 'attack' else float(info['velocidad_declarada'] or 0.0)
sc = bpy.context.scene
Hgt = ficha['size_m']['height']; Lng = ficha['size_m']['length_y']
total = 120 if accion != 'attack' else max(2 * N + 12, 72)
# ---------------------------------------------------------------- animación: tira NLA repetida + traslación
ad = arm.animation_data
ad.action = None
tr = ad.nla_tracks.new(); tr.name = 'ciclo'
st = tr.strips.new('ciclo', f0, act)
st.action_frame_start, st.action_frame_end = f0, f1
st.repeat = math.ceil(total / N) + 1
st.frame_start = 1
st.extrapolation = 'HOLD'
mov = bpy.data.actions.new('traslado')
ad.action = mov
arm.location = (0, 0, 0); arm.keyframe_insert('location', frame=1)
arm.location = (0, -v * total / 24, 0); arm.keyframe_insert('location', frame=1 + total)
for fc in mov.fcurves:
    for kp in fc.keyframe_points:
        kp.interpolation = 'LINEAR'
ad.action_blend_type = 'REPLACE'
# ---------------------------------------------------------------- escena
for o in list(sc.objects):
    if o not in (arm, body):
        bpy.data.objects.remove(o)
clay = bpy.data.materials.new('clay'); clay.use_nodes = True
bs = clay.node_tree.nodes['Principled BSDF']; bs.inputs['Base Color'].default_value = (0.78, 0.74, 0.68, 1); bs.inputs['Roughness'].default_value = 0.5
body.data.materials.clear(); body.data.materials.append(clay)
bpy.ops.mesh.primitive_plane_add(size=200, location=(0, -50, 0)); suelo = bpy.context.object
gm = bpy.data.materials.new('grid'); gm.use_nodes = True; nt = gm.node_tree
ck = nt.nodes.new('ShaderNodeTexChecker'); ck.inputs['Scale'].default_value = 1.0
ck.inputs['Color1'].default_value = (0.16, 0.19, 0.24, 1); ck.inputs['Color2'].default_value = (0.42, 0.47, 0.54, 1)
tc = nt.nodes.new('ShaderNodeTexCoord'); mp = nt.nodes.new('ShaderNodeMapping'); mp.inputs['Scale'].default_value = (4, 4, 4)
mp.inputs['Location'].default_value = (0, 0, 0)
nt.links.new(tc.outputs['Generated' if False else 'Object'], mp.inputs['Vector']); nt.links.new(mp.outputs['Vector'], ck.inputs['Vector'])
nt.links.new(ck.outputs['Color'], nt.nodes['Principled BSDF'].inputs['Base Color'])
nt.nodes['Principled BSDF'].inputs['Roughness'].default_value = 0.8
suelo.data.materials.append(gm)
# tex coord 'Object' del plano: su origen está en y=-50, el patrón queda fijo en el mundo igualmente
sol = bpy.data.objects.new('sun', bpy.data.lights.new('sun', 'SUN')); sc.collection.objects.link(sol)
sol.data.energy = 4.0; sol.data.angle = math.radians(6); sol.rotation_euler = (math.radians(48), math.radians(8), math.radians(-30))
sc.world = bpy.data.worlds.new('w'); sc.world.use_nodes = True
sc.world.node_tree.nodes['Background'].inputs['Color'].default_value = (0.62, 0.66, 0.72, 1)
sc.world.node_tree.nodes['Background'].inputs['Strength'].default_value = 0.7
# cámara 3/4 lateral izquierda-delantera, misma por criatura; sigue la traslación declarada
piv = bpy.data.objects.new('piv', None); sc.collection.objects.link(piv)
piv.location = (0, 0, 0); piv.keyframe_insert('location', frame=1)
piv.location = (0, -v * total / 24, 0); piv.keyframe_insert('location', frame=1 + total)
for fc in piv.animation_data.action.fcurves:
    for kp in fc.keyframe_points:
        kp.interpolation = 'LINEAR'
cam = bpy.data.objects.new('cam', bpy.data.cameras.new('cam')); sc.collection.objects.link(cam); sc.camera = cam
cam.parent = piv
cam.data.lens = 40
d = max(Lng, Hgt) * 2.6
tgt = Vector((0, 0, Hgt * 0.42))
cam.location = tgt + Vector((d * 0.80, -d * 0.45, d * 0.30))
cam.rotation_euler = (tgt - cam.location).to_track_quat('-Z', 'Y').to_euler()
# ---------------------------------------------------------------- render
sc.render.engine = 'BLENDER_EEVEE_NEXT'
try:
    sc.eevee.taa_render_samples = 16
    sc.eevee.use_shadows = True
except Exception:
    pass
sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = 1280, 720, 100
sc.render.fps, sc.render.fps_base = 24, 1
sc.frame_start, sc.frame_end = 1, total
sc.view_settings.view_transform = 'Standard'
sc.render.use_stamp = True
for k in ('use_stamp_date', 'use_stamp_time', 'use_stamp_render_time', 'use_stamp_frame', 'use_stamp_frame_range',
          'use_stamp_memory', 'use_stamp_hostname', 'use_stamp_camera', 'use_stamp_lens', 'use_stamp_scene',
          'use_stamp_marker', 'use_stamp_filename', 'use_stamp_sequencer_strip'):
    if hasattr(sc.render, k):
        setattr(sc.render, k, False)
sc.render.use_stamp_note = True; sc.render.stamp_note_text = etiqueta; sc.render.stamp_font_size = 26
sc.render.stamp_background = (0, 0, 0, 0.6)
sc.render.image_settings.file_format = 'FFMPEG'
sc.render.ffmpeg.format = 'MPEG4'; sc.render.ffmpeg.codec = 'H264'
sc.render.ffmpeg.constant_rate_factor = 'HIGH'; sc.render.ffmpeg.ffmpeg_preset = 'GOOD'
sc.render.filepath = out
bpy.ops.render.render(animation=True)
print('CLIP OK', out, 'cuadros', total, 'v', v, 'N', N)
