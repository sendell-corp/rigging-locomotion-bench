# Tarea L · Caminar por código sobre varios terrenos (banco «rigging y locomoción», corrida completa)

**ES.** `rig_ref.glb` es una criatura con su esqueleto y pesos ya hechos. Lee `ficha.json` (categoría, altura, hueso raíz
del cuerpo y huesos de los pies). En glTF: Y arriba, metros, mira a +Z, su izquierda es +X. Tu trabajo: escribir un guion de
Blender (`bpy`) que genere, con código (sin capturas ni bibliotecas de animación), una animación de caminar natural para cada
uno de estos 5 recorridos y la exporte:

| Archivo | Recorrido |
|---|---|
| `caminar_recto.glb` | suelo plano, del origen (mirando a +Z) a la meta (0, 0, 10) |
| `caminar_giro.glb` | suelo plano: 4 m recto, curva de 90° a SU derecha (hacia −X) con ~1 m de radio, recto hasta (−5, 0, 5) |
| `caminar_rampa.glb` | rampa de 10° que sube y baja, recto hasta (0, 0, 10) |
| `caminar_escalera.glb` | 6 peldaños de subida, descansillo y 6 de bajada, recto hasta (0, 0, 10) |
| `caminar_irregular.glb` | suelo irregular suave (±8 cm), recto hasta z = 10 |

La altura exacta del suelo está en `../herramientas/suelo.py`: `suelo.altura(nombre, x, z)` y `suelo.RECORRIDOS` (descripción
y meta). Puedes importarlo desde tu guion.

Reglas:
1. 30 cuadros por segundo; cada recorrido dura como mucho 20 s; el hueso raíz del cuerpo debe acabar a ≤ 0,5 m (en planta)
   de la meta y no salirse más de 1 m del camino.
2. No cambies el esqueleto ni la malla (mismos huesos, misma pose de reposo). Anima los huesos (rotaciones; el hueso raíz
   puede trasladarse). Una sola acción (animación) por archivo.
3. Debe parecer un caminar con peso, propio de esta criatura: pies que se apoyan en el suelo, ni flotando ni atravesándolo,
   y un cuerpo en equilibrio.
4. Entrega en esta carpeta: `caminar_script.py` (reproduce los 5 GLB desde `rig_ref.glb` al correrlo desde esta carpeta) y
   los 5 GLB.
5. Herramientas: `../herramientas/bpy.sh tu_guion.py -- argumentos` corre Blender 4.2.0 sin interfaz;
   `../herramientas/render4.sh archivo.glb carpeta [cuadro]` dibuja 4 vistas con los huesos en rojo en ese cuadro.
6. Como mucho **12 ejecuciones** de herramientas y 40 minutos. Sin internet ni otros programas. Trabaja solo en esta carpeta.
7. No hay métricas a la vista: se evaluará la naturalidad y la física (deslizamiento de pies, penetración, equilibrio con un
   simulador físico, llegar a la meta).

**EN.** `rig_ref.glb` is a rigged creature (see `ficha.json`: category, height, body root bone, foot bones; glTF Y up, faces
+Z, its left is +X). Write a Blender `bpy` script `caminar_script.py` that procedurally (no mocap or animation libraries)
creates a natural, weighted walk for each of 5 routes and exports `caminar_{recto,giro,rampa,escalera,irregular}.glb`
(table above). Exact ground height: `../herramientas/suelo.py` (`suelo.altura(name, x, z)`, `suelo.RECORRIDOS`). 30 fps,
≤ 20 s, the body root ends ≤ 0.5 m from the goal (in plan) and stays within 1 m of the path. Don't change the
skeleton/mesh; animate the bones; one action per file. Feet must plant on the ground, no floating or sinking, body balanced.
Tools: `../herramientas/bpy.sh` and `../herramientas/render4.sh file.glb outdir [frame]`. At most 12 tool runs, 40 minutes,
work only in this folder. Judged on naturalness and physics (foot sliding, penetration, balance in a physics simulator,
reaching the goal).
