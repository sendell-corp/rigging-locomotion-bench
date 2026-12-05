# Vistas ortográficas (frente y lado) de una malla para colocar a mano los marcadores de Mesh2Motion (protocolo §4.4).
# blender -b -P render_marcas.py -- <malla.glb> <salida_prefijo>   → <prefijo>_frente.png, <prefijo>_lado.png, <prefijo>.json
# Píxel (u, v) → mundo (Blender, Z arriba): frente: x = x0 + u·m, z = z1 − v·m; lado: y = y0 + u·m, z = z1 − v·m.
import json, math, sys
import bpy
from mathutils import Vector
a = sys.argv[sys.argv.index('--') + 1:]
src, pre = a[0], a[1]
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=src)
sc = bpy.context.scene
ms = [o for o in sc.objects if o.type == 'MESH']
pts = [o.matrix_world @ v.co for o in ms for v in o.data.vertices]
lo = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
hi = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
mat = bpy.data.materials.new('g'); mat.diffuse_color = (0.75, 0.75, 0.75, 1)
for o in ms:
    o.data.materials.clear(); o.data.materials.append(mat)
sc.render.engine = 'BLENDER_WORKBENCH'
sc.display.shading.light = 'STUDIO'
sc.display.shading.show_xray = True
sc.display.shading.xray_alpha = 0.6
R = 1000
sc.render.resolution_x = sc.render.resolution_y = R
cam = bpy.data.objects.new('c', bpy.data.cameras.new('c')); sc.collection.objects.link(cam); sc.camera = cam
cam.data.type = 'ORTHO'
info = {}
for nombre, eje in (('frente', 'x'), ('lado', 'y')):
    ext = max((hi - lo).x if eje == 'x' else (hi - lo).y, (hi - lo).z) * 1.1
    cam.data.ortho_scale = ext
    c = (lo + hi) / 2
    if eje == 'x':
        cam.location = Vector((c.x, lo.y - 5, c.z)); cam.rotation_euler = (math.pi / 2, 0, 0)
        info[nombre] = {'u0': c.x - ext / 2, 'z1': c.z + ext / 2, 'm_por_px': ext / R, 'eje_u': 'x (Blender; +x = izquierda del personaje, a la DERECHA de la imagen)'}
    else:
        cam.location = Vector((hi.x + 5, c.y, c.z)); cam.rotation_euler = (math.pi / 2, 0, math.pi / 2)
        info[nombre] = {'u0': c.y - ext / 2, 'z1': c.z + ext / 2, 'm_por_px': ext / R, 'eje_u': 'y (Blender; el personaje mira a -y, a la IZQUIERDA de la imagen)'}
    sc.render.filepath = f'{pre}_{nombre}.png'
    bpy.ops.render.render(write_still=True)
json.dump(info, open(pre + '.json', 'w'), indent=1)
print('MARCAS OK', pre)
