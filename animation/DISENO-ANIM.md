# Pista A (animación) · diseño declarado ANTES de correr concursantes

Written by Claude (assistant agent), 5/12/2026. Scope: «3 criaturas × 3 acciones, 4 IA» = gorila (5), bicho de 6 patas (1) y centauro (3) × caminar, correr y atacar × GPT, Claude Sonnet 5.5, Claude Opus 5.5 y Claude Fable = **36 tareas, 1 intento cada una**. 

Lección que la pista encarna: un agente que anima por guion sin mirar produce movimiento roto. Por eso **todos los concursantes tienen la herramienta MIRAR** y se anota cuántas veces la usó cada uno.

Este archivo, `arnes/umbrales.anim.json` (sha256 `f393f76b…`) y `arnes/metricas_anim.py` (sha256 `3fa95b37…`) quedaron fijados antes de la primera tarea de concursante. Si después cambio algo, lo anoto abajo con el motivo.

## 1. Rig fijo por criatura (solo se compara la animación)

**Regla:** de la pista R/M (`v2/resultados/TABLAS.md`) gana el rig con menos banderas R. Si hay empate, menos banderas M; luego menor volumen M mediano; luego menor estiramiento p99.

| Criatura | Rig elegido | Por qué |
|---|---|---|
| 1 bicho | Claude Opus 5.5 (`corrida/opus/r_c1`) | 1 bandera R, la única con 1 |
| 3 centauro | Claude Sonnet 5.5 (`corrida/sonnet/r_c3`) | empate a 1 R con GPT y Opus; los tres tienen bandera M; volumen 4,1 % = Opus < GPT 9,9 %; estiramiento 65 % < Opus 85 % |
| 5 gorila | Claude Sonnet 5.5 (`corrida/sonnet/r_c5`) | 1 bandera R, la única con 1 |

- **Aviso de equidad:** dos rigs son de Sonnet y uno de Opus. Lo hizo otra sesión de esos modelos y el rig es el mismo para los cuatro, pero conviene tenerlo en cuenta.
- **Preparación** (`arnes/preparar_rig.py`): se importa el `rig.glb` en Blender 4.2.0 y solo quedan la armadura `rig` y la malla `body`. Se quita la icosfera de forma de hueso que mete el importador glTF y se pone 24 fps. Salen `rigs/criatura-N.blend` y `rigs/criatura-N.info.json`, con el reposo de cada hueso.
- **Ficha por criatura** (`fichas/criatura-N.json`, en inglés):
  - huesos por pata y brazo, y cuáles son pie o mano;
  - tamaño, frente −Y, izquierda +X y suelo z = 0;
  - hueso raíz y altura de cadera;
  - zona de pie y familia de marcha;
  - huesos «golpeadores» que se siguen en el ataque.
- **Al concursante le llega la ficha sin la línea `rig_from`.**

## 2. Enunciado (idéntico para todos, en inglés)

Está en `corrida/plantilla/ENUNCIADO.md`; solo cambia el nombre de la acción.
- **Entrega:** un `anim_script.py` que, corrido como `blender -b rig.blend -P anim_script.py`, crea la Action `walk`, `run` o `attack` en la armadura `rig`, a 24 fps.
- **Ciclo:** `use_frame_range`, cuadros 1..1+N, y el cuadro 1+N igual al 1.
- **Caminar y correr:** en el sitio, con `action["speed_mps"]` declarada. El arnés traslada el objeto armadura hacia −Y a esa velocidad.
- **Atacar:** un golpe claro con anticipación, impacto y recuperación, que vuelve a la pose inicial (velocidad 0).
- **Solo transformaciones de hueso.** Las restricciones y los objetos o huesos de ayuda se hornean: **el arnés borra restricciones, drivers y curvas que no sean de huesos antes de medir y de dibujar.**

## 3. Herramientas del concursante (las mismas para los cuatro)

Están en `corrida/plantilla/herramientas/`. Blender corre en una máquina Windows con 8 GB de VRAM sobre una copia limpia de la carpeta, con CPU y 4 hilos, y un candado para que solo haya un Blender mío a la vez.
- **`look.sh`** (MIRAR):
  - corre su guion y dibuja `look/<acción>_sheet.png` con Cycles en CPU;
  - la hoja tiene 5 × 4 viñetas de 360 × 270: filas 1–2, vista lateral fija algo elevada, con la criatura avanzando a su velocidad sobre una cuadrícula de 25 cm; filas 3–4, vista 3/4 delantera que la sigue;
  - salen 10 cuadros del ciclo, sombreado de arcilla, huesos en rojo con `--huesos` y cuadros elegidos con `--cuadros`;
  - además imprime las métricas.
- **`measure.sh`:** solo las métricas, en texto, con las mismas cifras y banderas que el arnés.
- **`bpy.sh script.py`:** cualquier guion con `rig.blend` abierto.
- **Límites iguales para todos:**
  - **12 ejecuciones** de herramienta por tarea, que se cuentan con un contador por tarea;
  - 30 min anunciados y 40 min de corte duro;
  - Claude: `--max-turns 60`;
  - las mismas herramientas de lectura y escritura de la v2;
  - las métricas se calculan siempre con la ficha oficial, no con la copia de la carpeta.
- **Cuántas veces miró cada uno:** se cuentan las llamadas a `look.sh` y las veces que abrió un PNG (Read de Claude, `view_image` de Codex).

## 4. Métricas (`arnes/metricas_anim.py`) y umbrales (`arnes/umbrales.anim.json`)

**Muestreo:** se toma la malla deformada que evalúa Blender en cada cuadro 1..1+N, con la traslación del arnés y(t) = −v·t/24.

**Conjuntos de pie:** son los vértices con z de reposo menor que `foot_zone_m` (8 cm en el bicho, 15 cm en el centauro y el gorila). Cada uno va al grupo de pie más cercano por distancia a los segmentos de sus huesos de pie. Es geométrico a propósito: no depende de los pesos, porque en el gorila la planta derecha estaba pesada a otro hueso. El ciclo se trata como cíclico.

| Métrica | Definición | Bandera si… |
|---|---|---|
| deslizamiento | por pie, suma del desplazamiento horizontal de los vértices que siguen a < 2 cm del suelo en t y t+1 (con velocidad vertical < 0,15 m/s), dividida por los apoyos | > **2,0 cm por paso** (el mismo valor que la v1) |
| penetración | el punto más bajo de toda la malla bajo z = 0 | > **1,5 cm** |
| flotación | % de cuadros en que nada de la malla está a < 2 cm | caminar y atacar > **5 %**; correr > **60 %** (se permite fase de vuelo) |
| cierre del ciclo | máx. distancia de un vértice entre el cuadro 1+N y el 1 | > **1 % de la altura** |
| tirones | salto de UN cuadro: g_t = \|a_t\| − \|a_{t−1}+a_t+a_{t+1}\| (p99 de vértices). Vale 2·salto en un salto y 0 en un arranque o parada bruscos | g_t > **1 % de la altura** (salto > 0,5 %) en algún cuadro |
| apoyo estable | % de cuadros con contacto en que el centroide de la malla cae dentro del casco convexo de los vértices a < 2 cm | caminar: hexápodo < **70 %**, cuadrúpedo < **50 %**; atacar < **70 %**; bípedo y correr: solo informativo |
| coordinación de la marcha | fase del centro del apoyo de cada pie (armónico del nº de pasos por ciclo), comparada con los patrones plausibles con desfase libre y espejo izquierda/derecha | error medio > **0,1 de ciclo**; pies con distinto nº de pasos; o un pie que no pisa o no se levanta |
| caminar / correr de verdad | factor de apoyo medio | caminar < **0,45**; correr > **0,6** |
| ataque | efector = el hueso golpeador con mayor recorrido de golpe. Golpe = tramo de máxima velocidad; anticipación = retroceso contra la dirección del golpe antes del pico; recuperación = cuadros tras el impacto | recorrido < **10 % de la altura**; anticipación < **8 % del recorrido** o < 2 cuadros; > 2 picos de velocidad; < 4 cuadros de recuperación |
| rig intacto | reposo de los huesos frente al rig fijo | algún hueso movido > 1 mm o borrado |
| duración | ciclo de caminar 0,3–4 s, de correr 0,2–3 s y de atacar 0,6–5 s | fuera de rango |

**Patrones plausibles:**
- **Bicho:**
  - caminar: trípode, ripple, onda o tetrápodo;
  - correr: solo trípode.
- **Centauro, y gorila sobre nudillos** (el gorila es cuadrúpedo si una mano toca el suelo ≥ 20 % del ciclo; si no, es bípedo):
  - caminar: secuencia lateral, secuencia diagonal o trote;
  - correr: trote, ambladura, medio galope, galope transverso o rotatorio, o salto en bote (bound).
- **Bípedo:** pies alternos.
- **Límite conocido:** el medio galope y la secuencia lateral distan solo 0,083 de ciclo, así que el clasificador puede confundirlos. Es 2 de 36 en la prueba sintética.

**Informativo:** número de Froude, amplitud del balanceo de brazos (centauro y gorila) y velocidad pico del golpe.

## 5. Validación (defectos sembrados, `validacion/`, antes de los concursantes)

- **Base:** la referencia procedural `arnes/referencia_proc.py` (marcha por IK con patrón declarado; ataque por claves). No compite.
- **Defectos sembrados** con `arnes/sembrar.py`:

| Defecto | Bandera esperada | Sale |
|---|---|---|
| base ataque del centauro | ninguna | **ninguna** ✔ |
| velocidad declarada × 1,5 (bicho) | deslizamiento | ✔ |
| sin `speed_mps` | sin_velocidad | ✔ (y deslizamiento) |
| 6 patas en fase | coordinación | ✔ (y flotación) |
| las 3 izquierdas juntas y las 3 derechas juntas | estabilidad y coordinación | ✔ |
| hueso del reposo movido 2 cm | rig_modificado | ✔ |
| raíz −4 cm (centauro; también el gorila) | penetración | ✔ |
| raíz +6 cm | flotación | ✔ |
| último cuadro +5 cm | cierre del ciclo | ✔ |
| pico de 1 cuadro en `torso2` de 6°, 3° y 1,5° | tirones | ✔ en los 3 (el de 1,5° mueve la cabeza unos 2 cm) |
| ataque sin anticipación | sin_anticipacion | ✔ |
| ataque que no vuelve | cierre (y tirón en la costura) | ✔ |

- **Patrones de marcha sintéticos:** 34 de 36 casos (`validacion/marcha_sintetica.json`). Fallan los 2 casos de medio galope ↔ secuencia lateral.
- **La propia referencia de marcha tiene tirones reales:** el IK sin vector polar da vueltas de rodilla en el despegue, de 6–10 cm en un cuadro. El arnés los detectó y lo comprobé en la hoja de contactos (`ref/c1_walk_pop`). La referencia no es un objetivo de calidad: solo sirve de base para los defectos.

## 6. Jolt

- **No se adaptó en esta pasada.** El arnés v1 (`completa/arnes/loco.py` + `fisica.ts`) es genérico por ficha, pero su umbral de «mano invisible» se calibró con el clip del artista de cada criatura, y aquí no hay clip de artista.
- Además, las cápsulas del bicho de patas finas no están probadas. Sin calibración, la física no podría poner banderas honradas.
- **En su lugar:** estabilidad estática (centro de masa frente al polígono de apoyo).

## 7. Concursantes y equidad

| Concursante | Cómo |
|---|---|
| GPT `gpt-6.1-terra` | Codex CLI 0.163, esfuerzo `ultra`, sandbox `workspace-write` con red, `--json` para contar herramientas |
| Claude Sonnet 5.5 `claude-sonnet-5-5` | `claude -p --effort xhigh --safe-mode --max-turns 60 --max-budget-usd 6`, `dontAsk` con lista cerrada |
| Claude Opus 5.5 `claude-opus-5-5` | igual, con presupuesto de 10 USD de lista |
| Claude Fable **`claude-fable-5-2`** | igual, con presupuesto de 15 USD. La API lo acepta y responde con `"model":"claude-fable-5-2"`; el CLI 2.1.312 avisa `unrecognized_model`, así que su coste «de lista» puede ser una estimación del CLI |

**Diferencias que quedan:**
- GPT corre en `ultra` y Claude en `xhigh`, como en la v2.
- GPT puede usar cualquier comando de su sandbox; Claude solo la lista cerrada.
- Codex no tiene tope de turnos.

**Orden:**
1. Sonnet, una tarea como ensayo de todo el flujo, que incluye la puntuación y el clip.
2. Sonnet, el resto.
3. GPT, en paralelo con Sonnet (2 flujos como mucho por la RAM).
4. Opus.
5. Fable.

**Clasificación:**
- suma de banderas en las 9 tareas, menos es mejor;
- una tarea sin acción válida cuenta 8 banderas;
- desempate: más tareas limpias (0 banderas).

Mi juicio visual (bueno / mediocre / roto) va aparte y no se mezcla con las cifras.

## 8. Evidencia

- **Clip por tarea:** Eevee, 1280 × 720, 24 fps y la misma cámara y luz por criatura.
  - Caminar y correr: 5 s; la cámara acompaña a la velocidad declarada y la cuadrícula se ve pasar, así que el deslizamiento se nota.
  - Atacar: el golpe dos veces.
- **Composiciones 2×2** por criatura y acción, con el nombre del modelo, y hojas de contactos.
- **GPU:** solo para los clips finales.

## Cambios después de fijar
(ninguno por ahora)
- **5/12 21:31, arreglo de herramienta (no de métricas):** en el sandbox de Codex, un comando de acceso remoto falló por permisos del sandbox; GPT lo rodeó él mismo y gastó 1 ejecución en el bicho-caminar. Desde ahí el envoltorio lo evita para todos. No cambia nada para Claude.
- **Notas de la corrida (sin cambios de métricas ni umbrales):**
  - Opus y Fable empezaron a las 23:54 y no a las 22:00, por un fallo de mi lanzador encadenado (`pgrep` se encontraba a sí mismo). No cambia nada de las tareas.
  - El tiempo de cada tarea incluye la espera del candado de Blender: corrían 2 concursantes a la vez y solo había un Blender mío. Opus y Fable pasaron de los 30 min anunciados en varias tareas; el corte duro de 40 min no se alcanzó.
  - Opus en el centauro-correr terminó por `error_max_turns` (61 turnos), pero ya había entregado el guion y se puntuó.
  - GPT no abrió ninguna hoja PNG (0 `view_image` en las 9 tareas) aunque llamó 24 veces a `look.sh`: se guió solo por las cifras que imprime la herramienta. Algunos de sus mensajes finales dicen «el render muestra…» sin haberlo abierto.
