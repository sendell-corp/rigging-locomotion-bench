# Defectos sembrados (validación de métricas). Se corre ENTRE el guion de animación y medir.py:
#   blender -b rig.blend -P referencia_proc.py -P sembrar.py -P medir.py -- <accion> <ficha> <out> ...   (env SEMILLA=...)
import json, math, os, sys
import bpy
from mathutils import Euler
sem = os.environ.get('SEMILLA', '')
a = sys.argv[sys.argv.index('--') + 1:]
accion, ficha = a[0], json.load(open(a[1], encoding='utf-8'))
arm = bpy.data.objects['rig']
act = arm.animation_data.action
f0, f1 = int(act.frame_start), int(act.frame_end)
root = ficha['root_bone']


def curvas(bone, prop):
    return [fc for fc in act.fcurves if fc.data_path == f'pose.bones["{bone}"].{prop}']


def sumar_loc_z(bone, dz, solo_frame=None):
    pb = arm.pose.bones[bone]
    fcs = curvas(bone, 'location')
    if not fcs:
        for f in range(f0, f1 + 1):
            pb.location = (0, 0, 0); pb.keyframe_insert('location', frame=f)
        fcs = curvas(bone, 'location')
    # el eje Z del mundo en el espacio local del hueso (reposo)
    M = arm.data.bones[bone].matrix_local.to_3x3().inverted()
    d = M @ __import__('mathutils').Vector((0, 0, dz))
    for fc in fcs:
        for kp in fc.keyframe_points:
            if solo_frame is None or int(round(kp.co[0])) == solo_frame:
                kp.co[1] += d[fc.array_index]; kp.handle_left[1] += d[fc.array_index]; kp.handle_right[1] += d[fc.array_index]
        fc.update()


def pico(bone, grados, frame):
    pb = arm.pose.bones[bone]
    pb.rotation_mode = 'XYZ'
    for f, ang in ((frame - 1, 0), (frame, grados), (frame + 1, 0)):
        pb.rotation_euler = Euler((math.radians(ang), 0, 0), 'XYZ')
        pb.keyframe_insert('rotation_euler', frame=f)
    for fc in curvas(bone, 'rotation_euler'):
        for kp in fc.keyframe_points:
            kp.interpolation = 'LINEAR'
    # fuera de esos 3 cuadros vuelve a 0 (las demás claves de rotation_euler no existían en la referencia de marcha)


if sem == 'velocidad_x1.5':
    act['speed_mps'] = float(act['speed_mps']) * 1.5
elif sem == 'sin_velocidad':
    del act['speed_mps']
elif sem.startswith('bajar_'):
    sumar_loc_z(root, -float(sem.split('_')[1]) / 100)
elif sem.startswith('subir_'):
    sumar_loc_z(root, float(sem.split('_')[1]) / 100)
elif sem.startswith('romper_cierre_'):
    sumar_loc_z(root, float(sem.split('_')[2]) / 100, solo_frame=f1)
elif sem.startswith('pico_'):
    _, bone, g = sem.split('_', 2)
    pico(bone, float(g), f0 + 20)
elif sem == 'no_vuelve':
    # el último cuadro repite la pose del golpe (cuadro f0+16)
    for fc in act.fcurves:
        v = fc.evaluate(f0 + 16)
        for kp in fc.keyframe_points:
            if int(round(kp.co[0])) == f1:
                kp.co[1] = v; kp.handle_left[1] = v; kp.handle_right[1] = v
        fc.update()
elif sem == 'mover_reposo':
    bpy.context.view_layer.objects.active = arm
    bpy.ops.object.mode_set(mode='EDIT')
    eb = arm.data.edit_bones[ficha['legs'][list(ficha['legs'])[0]]['chain'][1]]
    eb.head.z += 0.02; eb.tail.z += 0.02
    bpy.ops.object.mode_set(mode='OBJECT')
print('SEMILLA', sem or '(ninguna)')
