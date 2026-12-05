# Tarea R · Rigging (banco «rigging y locomoción», corrida completa)

**ES.** En esta carpeta está `malla.glb`: la malla de una criatura, sin esqueleto, sin pesos y sin animaciones. Lee
`ficha.json` (categoría, altura, extremidades esperadas). Tu trabajo: escribir un guion de Python para Blender (`bpy`) que
cree un esqueleto (armadura) dentro de la malla, con jerarquía, asigne los pesos de piel y exporte el resultado a `rig.glb`.

Reglas:
1. Entrega en esta carpeta: `rig_script.py` (el guion; debe reproducir `rig.glb` desde `malla.glb` al correrlo de nuevo con
   `blender -b -P rig_script.py`, desde esta carpeta) y `rig.glb`.
2. El esqueleto debe servir para animar a la criatura caminando: todas sus extremidades, columna, cuello/cabeza y, si la
   tiene, la cola. Sin límite de huesos. Una sola raíz.
3. Pesos de piel normalizados (suman 1) y con 4 influencias por vértice como máximo (límite de glTF).
4. No muevas ni cambies la malla (mismos vértices, misma escala; en glTF Y arriba, mirando a +Z, su izquierda es +X).
5. Herramientas: `../herramientas/bpy.sh tu_guion.py -- argumentos` corre Blender 4.2.0 sin interfaz;
   `../herramientas/render4.sh archivo.glb carpeta` dibuja 4 vistas con los huesos en rojo (PNG) para que las mires.
6. Como mucho **10 ejecuciones** de herramientas (Blender o render) y 30 minutos. Sin internet ni otros programas 3D.
7. No hay más instrucciones ni métricas: se evaluará la calidad del rig (huesos dentro del cuerpo, jerarquía, topología,
   simetría, pesos y cómo se deforma la malla al doblar las articulaciones).
8. Trabaja solo dentro de esta carpeta.

**EN.** `malla.glb` is an unrigged creature mesh (see `ficha.json`: category, height, expected limbs). Write a Blender `bpy`
script `rig_script.py` that builds an armature with a single-root hierarchy inside the mesh (all limbs, spine, neck/head,
tail if any), assigns normalized skin weights (≤ 4 influences per vertex) and exports `rig.glb`; it must reproduce `rig.glb`
from `malla.glb` when re-run with `blender -b -P rig_script.py` from this folder. Do not modify the mesh (glTF: Y up, faces
+Z, its left is +X). Tools: `../herramientas/bpy.sh script.py -- args` (headless Blender 4.2.0) and
`../herramientas/render4.sh file.glb outdir` (4 views, bones in red). At most 10 tool runs and 30 minutes, no internet,
work only in this folder. Judged on rig quality (bones inside, hierarchy, topology, symmetry, weights, deformation).
