# Etapa 5 (v2): render idéntico para todos (evaluación a ciegas y video): material gris, terreno del recorrido a cuadros de
# 50 cm (para ver el deslizamiento), misma luz, cámara que sigue a la raíz de lado-3/4 con suavizado, 30 fps, EEVEE.
# blender -b -P render_clip.py -- <rig_ref.glb> <colocado.npz> <salida.mp4> <recorrido> <hueso_raiz> [segundos=12] [ancho=854]
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bpy  # noqa: E402
import numpy as np  # noqa: E402
from mathutils import Matrix, Vector  # noqa: E402

import bcomun as bc  # noqa: E402

a = bc.args()
rig_p, clip_p, out, recorrido, raiz = a[0], a[1], os.path.abspath(a[2]), a[3], a[4]
seg = float(a[5]) if len(a) > 5 else 12.0
ancho = int(a[6]) if len(a) > 6 else 854
import terreno  # noqa: E402
bc.importar(rig_p)
arm, piel = bc.armadura_y_mallas()
d = np.load(clip_p)
nombres = [str(x) for x in d['nombres']]
P = d['poses']
T = len(P)
seg = min(seg, T / 30)
Mw_inv = np.linalg.inv(np.array(arm.matrix_world))
rest = {b.name: np.array(b.matrix_local) for b in arm.data.bones}
ix = {n: i for i, n in enumerate(nombres)}
orden = [b.name for b in arm.data.bones]   # Blender guarda los huesos con el padre antes que el hijo
sc = bpy.context.scene
sc.render.fps = 30
sc.frame_start, sc.frame_end = 1, int(seg * 30)
for pb in arm.pose.bones:
    pb.rotation_mode = 'QUATERNION'
pel = []
for f in range(int(seg * 30)):
    k = min(f, T - 1)
    # matriz de piel del clip (pose · reposo⁻¹ del propio archivo) aplicada al reposo de esta importación: así no importa
    # cómo orientó cada importador los ejes locales de los huesos
    Ma = {n: Mw_inv @ (P[k, ix[n]] @ np.linalg.inv(d['reposo'][ix[n]]) @ (np.array(arm.matrix_world) @ rest[n])) for n in orden}
    for n in orden:
        b = arm.data.bones[n]
        if b.parent:
            rel = np.linalg.inv(rest[b.parent.name]) @ rest[n]
            basis = np.linalg.inv(rel) @ np.linalg.inv(Ma[b.parent.name]) @ Ma[n]
        else:
            basis = np.linalg.inv(rest[n]) @ Ma[n]
        pb = arm.pose.bones[n]
        pb.matrix_basis = Matrix(basis.tolist())
        pb.keyframe_insert('location', frame=f + 1)
        pb.keyframe_insert('rotation_quaternion', frame=f + 1)
    pel.append(P[k, ix[raiz], :3, 3])
pel = np.array(pel)

# material gris y suelo a cuadros
gris = bpy.data.materials.new('gris')
gris.use_nodes = True
gris.node_tree.nodes['Principled BSDF'].inputs['Base Color'].default_value = (0.55, 0.55, 0.55, 1)
gris.node_tree.nodes['Principled BSDF'].inputs['Roughness'].default_value = 0.6
for m in piel:
    m.data.materials.clear()
    m.data.materials.append(gris)
# terreno del recorrido: malla de la rejilla de alturas (2 cm en el plano de la escalera; 5 cm en el resto)
suelo_n = terreno.suelo_de(recorrido)
paso = 0.02 if suelo_n == 'escalera' else 0.05
xs = np.arange(-3.0, 3.0 + 1e-9, paso) if recorrido != 'giro' else np.arange(-7.0, 2.0 + 1e-9, paso)
ys = np.arange(-12.0, 2.0 + 1e-9, paso)
X, Y = np.meshgrid(xs, ys)
Z = terreno.altura(suelo_n, X, Y)
verts = [(float(x), float(y), float(z)) for x, y, z in zip(X.ravel(), Y.ravel(), Z.ravel())]
nx = len(xs)
caras = [(j * nx + i, j * nx + i + 1, (j + 1) * nx + i + 1, (j + 1) * nx + i) for j in range(len(ys) - 1) for i in range(nx - 1)]
me = bpy.data.meshes.new('terreno')
me.from_pydata(verts, [], caras)
me.update()
ob = bpy.data.objects.new('terreno', me)
sc.collection.objects.link(ob)
bpy.context.view_layer.objects.active = ob
ob.select_set(True)
suelo = bpy.context.object
ms = bpy.data.materials.new('suelo')
ms.use_nodes = True
nt = ms.node_tree
chk = nt.nodes.new('ShaderNodeTexChecker')
tc = nt.nodes.new('ShaderNodeTexCoord')
nt.links.new(tc.outputs['Object'], chk.inputs['Vector'])
chk.inputs['Scale'].default_value = 2.0      # coordenadas de objeto en metros: cuadros de 50 cm
chk.inputs['Color1'].default_value = (0.32, 0.32, 0.32, 1)
chk.inputs['Color2'].default_value = (0.22, 0.22, 0.22, 1)
nt.links.new(chk.outputs['Color'], nt.nodes['Principled BSDF'].inputs['Base Color'])
suelo.data.materials.append(ms)
sol = bpy.data.objects.new('sol', bpy.data.lights.new('sol', 'SUN'))
sol.data.energy = 3.0
sol.rotation_euler = (math.radians(50), 0, math.radians(30))
sc.collection.objects.link(sol)
sc.world = bpy.data.worlds.new('w')
sc.world.color = (0.05, 0.05, 0.06)

# cámara que sigue a la raíz (media móvil de 1 s), de lado-3/4, a 4,5 m (escalada con la altura de la criatura)
ALTO = float(max(np.array(d['reposo'])[:, 2, 3].max(), 0.5))
cam = bpy.data.objects.new('cam', bpy.data.cameras.new('cam'))
sc.collection.objects.link(cam)
sc.camera = cam
cam.data.lens = 35
k = 30
pad = np.pad(pel, ((k // 2, k // 2), (0, 0)), mode='edge')
suave = np.array([pad[i:i + k].mean(0) for i in range(len(pel))])
for f, c in enumerate(suave):
    obj = Vector((c[0], c[1], float(terreno.altura(suelo_n, c[0], c[1])) + 0.95 * ALTO / 1.8))
    pos = obj + Vector((3.6, -2.2, 0.9)) * (ALTO / 1.8)
    cam.location = pos
    cam.rotation_euler = (obj - pos).to_track_quat('-Z', 'Y').to_euler()
    cam.keyframe_insert('location', frame=f + 1)
    cam.keyframe_insert('rotation_euler', frame=f + 1)

sc.render.engine = 'BLENDER_EEVEE_NEXT'
sc.render.resolution_x, sc.render.resolution_y = ancho, int(round(ancho * 9 / 16 / 2) * 2)
sc.render.image_settings.file_format = 'FFMPEG'
sc.render.ffmpeg.format = 'MPEG4'
sc.render.ffmpeg.codec = 'H264'
sc.render.ffmpeg.constant_rate_factor = 'MEDIUM'
sc.render.filepath = out
sc.eevee.taa_render_samples = 16
bpy.ops.render.render(animation=True)
print('RENDER OK', out, 'cuadros', int(seg * 30), 'clip', T)
