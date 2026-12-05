# Línea base clásica (no concursa): el esqueleto del artista + pesos automáticos de Blender (difusión de calor).
# blender -b -P base_heat.py -- <rig_ref.glb> <salida.glb>
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bpy
import bcomun as bc
src, out = bc.args()[:2]
bc.importar(src)
arm, piel = bc.armadura_y_mallas()
m = piel[0]
for md in list(m.modifiers):
    m.modifiers.remove(md)
m.vertex_groups.clear()
mw = m.matrix_world.copy(); m.parent = None; m.matrix_world = mw
for b in arm.data.bones:
    b.use_deform = b.name != 'root'
bpy.ops.object.select_all(action='DESELECT')
m.select_set(True); arm.select_set(True)
bpy.context.view_layer.objects.active = arm
bpy.ops.object.parent_set(type='ARMATURE_AUTO')
sin = sum(1 for v in m.data.vertices if not v.groups)
modo = 'calor'
if sin > 0.5 * len(m.data.vertices):
    # el calor falla en mallas con capas/no-variedades (el abrigo): alternativa clásica, envolventes de Blender
    print('CALOR FALLA: vertices sin peso', sin)
    m.parent = None
    for md in list(m.modifiers):
        m.modifiers.remove(md)
    m.vertex_groups.clear()
    bpy.ops.object.select_all(action='DESELECT')
    m.select_set(True); arm.select_set(True)
    bpy.context.view_layer.objects.active = arm
    bpy.ops.object.parent_set(type='ARMATURE_ENVELOPE')
    modo = 'envolvente'
    sin = sum(1 for v in m.data.vertices if not v.groups)
# glTF admite 4 influencias: el exportador recorta y renormaliza (igual para todos los .blend que lleguen)
bpy.ops.object.select_all(action='DESELECT')
m.select_set(True); arm.select_set(True)
bpy.ops.export_scene.gltf(filepath=out, export_format='GLB', use_selection=True, export_animations=False, export_skins=True)
print('BASE HEAT OK', out, 'modo', modo, 'vertices sin peso', sin)
