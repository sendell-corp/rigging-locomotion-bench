# Herramienta del agente: 4 vistas (frente, lado, espalda, 3/4) de un GLB, con los huesos dibujados como palos rojos
# encima de la malla semitransparente. Si el GLB tiene animación, renderiza el cuadro pedido.
# blender -b -P render4.py -- <entrada.glb> <carpeta_salida> [cuadro]
import math, os, sys
import bpy
from mathutils import Vector
a = sys.argv[sys.argv.index('--') + 1:]
src, out = a[0], a[1]
cuadro = int(a[2]) if len(a) > 2 else None
os.makedirs(out, exist_ok=True)
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=src)
sc = bpy.context.scene
if cuadro is not None:
    sc.frame_set(cuadro)
bpy.context.view_layer.update()
dg = bpy.context.evaluated_depsgraph_get()
mallas = [o for o in sc.objects if o.type == 'MESH']
pts = []
for o in mallas:
    e = o.evaluated_get(dg)
    pts += [e.matrix_world @ v.co for v in e.to_mesh().vertices]
lo = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
hi = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
c, h = (lo + hi) / 2, max(hi - lo)
mat = bpy.data.materials.new('gris'); mat.diffuse_color = (0.8, 0.8, 0.8, 0.35)
for o in mallas:
    o.data.materials.clear(); o.data.materials.append(mat)
rojo = bpy.data.materials.new('rojo'); rojo.diffuse_color = (1, 0.1, 0.1, 1)
for arm in [o for o in sc.objects if o.type == 'ARMATURE']:
    for pb in arm.pose.bones:
        a1, b1 = arm.matrix_world @ pb.head, arm.matrix_world @ pb.tail
        d = b1 - a1
        if d.length < 1e-5:
            continue
        bpy.ops.mesh.primitive_cylinder_add(radius=h * 0.006, depth=d.length, location=(a1 + b1) / 2)
        cyl = bpy.context.object
        cyl.rotation_mode = 'QUATERNION'; cyl.rotation_quaternion = Vector((0, 0, 1)).rotation_difference(d)
        cyl.data.materials.append(rojo)
        bpy.ops.mesh.primitive_uv_sphere_add(radius=h * 0.012, location=a1); bpy.context.object.data.materials.append(rojo)
sc.render.engine = 'BLENDER_WORKBENCH'
sc.display.shading.color_type = 'MATERIAL'
sc.display.shading.show_xray = False
sc.render.resolution_x = sc.render.resolution_y = 640
cam = bpy.data.objects.new('cam', bpy.data.cameras.new('cam')); sc.collection.objects.link(cam); sc.camera = cam
cam.data.type = 'ORTHO'; cam.data.ortho_scale = h * 1.15
for nombre, ang in (('frente', 0), ('lado', 90), ('espalda', 180), ('tres_cuartos', 45)):
    r = math.radians(ang)
    cam.location = c + Vector((math.sin(r) * h * 3, -math.cos(r) * h * 3, 0))
    cam.rotation_euler = (math.pi / 2, 0, r)
    sc.render.filepath = os.path.join(out, nombre + '.png')
    bpy.ops.render.render(write_still=True)
print('RENDER4 OK', out)
