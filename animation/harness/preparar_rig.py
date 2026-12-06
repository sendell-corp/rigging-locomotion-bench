# Prepara el rig fijo de una criatura para la pista A: importa el rig.glb elegido, deja solo armadura + malla,
# 24 fps, guarda rig.blend y un json con huesos (cabeza/cola en mundo, padre, longitud) y medidas de la malla.
# blender -b --factory-startup -P preparar_rig.py -- <rig.glb> <rig.blend> <info.json>
import bpy, sys, json
from mathutils import Vector
a = sys.argv[sys.argv.index('--') + 1:]
src, dst, info = a
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=src)
sc = bpy.context.scene
arms = [o for o in sc.objects if o.type == 'ARMATURE']
meshes = [o for o in sc.objects if o.type == 'MESH' and len(o.vertex_groups) > 0 and any(m.type == 'ARMATURE' for m in o.modifiers)]
assert len(arms) == 1, arms
arm = arms[0]
for o in list(sc.objects):
    if o not in arms and o not in meshes:
        bpy.data.objects.remove(o)
for me in [m for m in bpy.data.meshes if m.users == 0]: bpy.data.meshes.remove(me)
for act in list(bpy.data.actions):
    bpy.data.actions.remove(act)
arm.name = 'rig'; arm.data.name = 'rig'
for i, m in enumerate(meshes):
    m.name = 'body' if i == 0 else f'body.{i}'
    m.parent = arm if m.parent is None else m.parent
sc.render.fps = 24; sc.render.fps_base = 1
sc.frame_start, sc.frame_end = 1, 48
if arm.animation_data: arm.animation_data.action = None
for pb in arm.pose.bones:
    pb.location = (0, 0, 0); pb.rotation_quaternion = (1, 0, 0, 0); pb.rotation_euler = (0, 0, 0); pb.scale = (1, 1, 1)
bpy.context.view_layer.update()
Mw = arm.matrix_world
dg = bpy.context.evaluated_depsgraph_get()
pts = []
for m in meshes:
    e = m.evaluated_get(dg); me = e.to_mesh()
    pts += [e.matrix_world @ v.co for v in me.vertices]
lo = [min(p[i] for p in pts) for i in range(3)]; hi = [max(p[i] for p in pts) for i in range(3)]
bones = []
for b in arm.data.bones:
    h = Mw @ b.head_local; t = Mw @ b.tail_local
    bones.append({'name': b.name, 'parent': b.parent.name if b.parent else None,
                  'head': [round(x, 4) for x in h], 'tail': [round(x, 4) for x in t], 'length': round(b.length, 4),
                  'children': [c.name for c in b.children]})
out = {'src': src, 'armature_matrix_world': [list(r) for r in Mw], 'mesh_objects': [m.name for m in meshes],
       'mesh_parent': [m.parent.name if m.parent else None for m in meshes],
       'mesh_min': lo, 'mesh_max': hi, 'n_bones': len(bones), 'bones': bones,
       'rotation_mode': arm.pose.bones[0].rotation_mode}
json.dump(out, open(info, 'w'), indent=1)
bpy.ops.wm.save_as_mainfile(filepath=dst, compress=True)
print('PREP OK', dst, len(bones), lo, hi)
