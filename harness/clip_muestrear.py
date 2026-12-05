# Etapa 1 (pistas L/T): muestrea un clip a 30 cuadros/s y guarda, por cuadro, la matriz de mundo de cada hueso.
# blender -b -P clip_muestrear.py -- <clip.glb> <salida.npz> [nombre_accion]
# Guarda: nombres, reposo (B,4,4) de ESTE archivo, poses (T,B,4,4), fps. Espacio de Blender (Z arriba).
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bpy  # noqa: E402
import numpy as np  # noqa: E402

import bcomun as bc  # noqa: E402

a = bc.args()
src, out = a[0], a[1]
pedida = a[2] if len(a) > 2 else None
bc.importar(src)
arm, piel = bc.armadura_y_mallas()
acts = list(bpy.data.actions)
if pedida:
    act = next(x for x in acts if x.name == pedida or x.name.startswith(pedida))
else:
    act = max(acts, key=lambda x: x.frame_range[1] - x.frame_range[0])
arm.animation_data_create()
arm.animation_data.action = act
sc = bpy.context.scene
fps_escena = sc.render.fps / sc.render.fps_base
f0, f1 = act.frame_range
dur = (f1 - f0) / fps_escena
n = int(round(dur * 30))
Mw = np.array(arm.matrix_world)
nombres = [b.name for b in arm.data.bones]
reposo = np.array([Mw @ np.array(b.matrix_local) for b in arm.data.bones])
poses = []
for k in range(n + 1):
    t = f0 + k / 30 * fps_escena
    sc.frame_set(int(np.floor(t)), subframe=float(t - np.floor(t)))
    poses.append([Mw @ np.array(arm.pose.bones[nm].matrix) for nm in nombres])
np.savez(out, nombres=np.array(nombres), reposo=reposo, poses=np.array(poses), fps=30.0, accion=act.name,
         duracion=dur, acciones=np.array([x.name for x in acts]))
print('CLIP OK', out, act.name, 'cuadros', n + 1, 'dur', round(dur, 3), 'acciones', len(acts))
