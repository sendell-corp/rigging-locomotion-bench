# Benchmark v2 · pista A (animación): tablas

Generado por `anim/arnes/tabla_anim.py`. Banderas «malo si…» (menos es mejor); sin acción válida = 8.
Umbrales en `anim/arnes/umbrales.anim.json` y diseño en `anim/DISENO-ANIM.md` (declarados antes de correr).
Rig fijo: bicho = rig de Opus (r_c1), centauro = rig de Sonnet (r_c3), gorila = rig de Sonnet (r_c5). 1 intento por tarea.

## Clasificación (suma de banderas en las 9 tareas)

| Concursante | Banderas | Tareas limpias | Tareas puntuadas | Llamadas a LOOK | PNG abiertos | Juicio visual (bueno/mediocre/roto) | Tiempo total | Uso |
|---|---|---|---|---|---|---|---|---|
| GPT gpt-6.1-terra (Codex, ultra) | **1** | 8 | 9/9 | 24 | 0 | 4/5/0 | 42 min | 11 099 361 tokens (Codex) |
| Claude Fable 5.2 (claude-fable-5-2) | **1** | 8 | 9/9 | 26 | 30 | 4/4/1 | 229 min | 81.75 USD de lista |
| Claude Opus 5.5 (claude-opus-5-5) | **2** | 7 | 9/9 | 31 | 45 | 6/1/2 | 256 min | 56.98 USD de lista |
| Claude Sonnet 5.5 (claude-sonnet-5-5) | **5** | 4 | 9/9 | 53 | 35 | 2/7/0 | 154 min | 17.45 USD de lista |

## Criatura 1 · bicho 6 patas

| Acción | GPT gpt-6.1-terra (Codex, ultra) | Claude Sonnet 5.5 (claude-sonnet-5-5) | Claude Opus 5.5 (claude-opus-5-5) | Claude Fable 5.2 (claude-fable-5-2) |
|---|---|---|---|---|
| caminar | **0** (ninguna; desl 0.3 · pen 0.0 · tripod 0.004 · v 0.14) · visual: **bueno** | **0** (ninguna; desl 0.0 · pen 0.0 · tripod 0.01 · v 0.50) · visual: **bueno** | **0** (ninguna; desl 0.0 · pen 0.0 · tripod 0.016 · v 0.32) · visual: **bueno** | **0** (ninguna; desl 0.0 · pen 0.0 · tripod 0.005 · v 0.43) · visual: **bueno** |
| correr | **0** (ninguna; desl 0.2 · pen 0.0 · tripod 0.028 · v 0.72) · visual: **bueno** | **1** (tirones; desl 0.0 · pen 0.0 · tripod 0.016 · v 1.51) · visual: **mediocre** | **0** (ninguna; desl 0.0 · pen 0.0 · tripod 0.021 · v 1.50) · visual: **bueno** | **0** (ninguna; desl 0.0 · pen 0.0 · tripod 0.0 · v 2.00) · visual: **mediocre** |
| atacar | **0** (ninguna; desl 1.2 · pen 0.0 · golpe 0.75 m antic 18 %) · visual: **mediocre** | **1** (tirones; desl 0.3 · pen 0.8 · golpe 0.84 m antic 57 %) · visual: **mediocre** | **0** (ninguna; desl 0.0 · pen 0.0 · golpe 0.86 m antic 44 %) · visual: **bueno** | **0** (ninguna; desl 0.0 · pen 0.0 · golpe 0.70 m antic 38 %) · visual: **bueno** |

## Criatura 3 · centauro

| Acción | GPT gpt-6.1-terra (Codex, ultra) | Claude Sonnet 5.5 (claude-sonnet-5-5) | Claude Opus 5.5 (claude-opus-5-5) | Claude Fable 5.2 (claude-fable-5-2) |
|---|---|---|---|---|
| caminar | **0** (ninguna; desl 1.0 · pen 0.0 · lateral_sequence_walk 0.005 · v 0.28) · visual: **bueno** | **0** (ninguna; desl 0.0 · pen 0.0 · lateral_sequence_walk 0.008 · v 0.64) · visual: **mediocre** | **0** (ninguna; desl 0.0 · pen 0.0 · lateral_sequence_walk 0.006 · v 0.64) · visual: **bueno** | **0** (ninguna; desl 0.3 · pen 0.0 · lateral_sequence_walk 0.008 · v 0.93) · visual: **bueno** |
| correr | **0** (ninguna; desl 0.0 · pen 0.0 · trot 0.012 · v 1.50) · visual: **bueno** | **0** (ninguna; desl 0.9 · pen 0.0 · trot 0.0 · v 2.60) · visual: **mediocre** | **1** (tirones; desl 0.2 · pen 0.0 · transverse_gallop 0.055 · v 3.60) · visual: **bueno** | **0** (ninguna; desl 0.0 · pen 0.0 · transverse_gallop 0.063 · v 5.00) · visual: **roto** |
| atacar | **0** (ninguna; desl 0.0 · pen 0.0 · golpe 1.26 m antic 48 %) · visual: **mediocre** | **0** (ninguna; desl 0.0 · pen 0.0 · golpe 2.20 m antic 60 %) · visual: **mediocre** | **0** (ninguna; desl 0.0 · pen 0.0 · golpe 2.06 m antic 70 %) · visual: **bueno** | **0** (ninguna; desl 0.0 · pen 0.0 · golpe 2.06 m antic 72 %) · visual: **mediocre** |

## Criatura 5 · gorila

| Acción | GPT gpt-6.1-terra (Codex, ultra) | Claude Sonnet 5.5 (claude-sonnet-5-5) | Claude Opus 5.5 (claude-opus-5-5) | Claude Fable 5.2 (claude-fable-5-2) |
|---|---|---|---|---|
| caminar | **0** (ninguna; desl 1.6 · pen 0.0 · lateral_sequence_walk 0.039 · v 0.30) · visual: **mediocre** | **1** (deslizamiento; desl 2.5 · pen 0.1 · diagonal_sequence_walk 0.0 · v 0.63) · visual: **mediocre** | **1** (deslizamiento; desl 3.0 · pen 0.0 · lateral_sequence_walk 0.006 · v 0.50) · visual: **mediocre** | **0** (ninguna; desl 1.2 · pen 0.1 · lateral_sequence_walk 0.006 · v 0.75) · visual: **mediocre** |
| correr | **1** (deslizamiento; desl 2.6 · pen 0.1 · trot 0.016 · v 1.50) · visual: **mediocre** | **1** (tirones; desl 1.1 · pen 0.0 · canter 0.074 · v 2.20) · visual: **mediocre** | **0** (ninguna; desl 1.5 · pen 0.0 · transverse_gallop 0.039 · v 3.40) · visual: **roto** | **0** (ninguna; desl 1.8 · pen 0.0 · trot 0.013 · v 3.25) · visual: **mediocre** |
| atacar | **0** (ninguna; desl 0.4 · pen 0.0 · golpe 2.41 m antic 26 %) · visual: **mediocre** | **1** (tirones; desl 0.5 · pen 0.1 · golpe 2.53 m antic 96 %) · visual: **bueno** | **0** (ninguna; desl 0.5 · pen 0.0 · golpe 1.96 m antic 57 %) · visual: **roto** | **1** (tirones; desl 1.7 · pen 0.0 · golpe 2.69 m antic 97 %) · visual: **bueno** |

## Uso por tarea

| Concursante | Tarea | Tiempo (s) | Herramientas (todas) | look / measure / bpy | PNG abiertos | Turnos | Tokens | Coste lista (USD) | Modelo servido |
|---|---|---|---|---|---|---|---|---|---|
| gpt | c1_walk | 229 | 14 | 3 / 3 / 2 | 0 | — | 970810 ent / 6301 sal | — | gpt-6.1-terra |
| gpt | c1_run | 445 | 20 | 3 / 6 / 3 | 0 | — | 2595390 ent / 10188 sal | — | gpt-6.1-terra |
| gpt | c1_attack | 239 | 7 | 2 / 0 / 1 | 0 | — | 833182 ent / 6868 sal | — | gpt-6.1-terra |
| gpt | c3_walk | 228 | 9 | 3 / 2 / 1 | 0 | — | 887559 ent / 6193 sal | — | gpt-6.1-terra |
| gpt | c3_run | 351 | 19 | 3 / 4 / 5 | 0 | — | 1572207 ent / 8902 sal | — | gpt-6.1-terra |
| gpt | c3_attack | 121 | 6 | 1 / 0 / 1 | 0 | — | 405983 ent / 3303 sal | — | gpt-6.1-terra |
| gpt | c5_walk | 282 | 12 | 3 / 3 / 2 | 0 | — | 1064663 ent / 7527 sal | — | gpt-6.1-terra |
| gpt | c5_run | 255 | 18 | 2 / 8 / 2 | 0 | — | 1188528 ent / 7858 sal | — | gpt-6.1-terra |
| gpt | c5_attack | 411 | 14 | 4 / 4 / 2 | 0 | — | 1513533 ent / 10366 sal | — | gpt-6.1-terra |
| sonnet | c1_walk | 413 | 14 | 2 / 0 / 2 | 2 | 15 | 708570 ent / 40315 sal | 0.72 | claude-sonnet-5-5 |
| sonnet | c1_run | 826 | 40 | 3 / 5 / 3 | 3 | 41 | 2859235 ent / 80119 sal | 1.53 | claude-sonnet-5-5 |
| sonnet | c1_attack | 895 | 20 | 8 / 0 / 2 | 3 | 21 | 1479003 ent / 76096 sal | 1.32 | claude-sonnet-5-5 |
| sonnet | c3_walk | 1021 | 76 | 6 / 2 / 2 | 3 | 77 | 5169786 ent / 102410 sal | 2.11 | claude-sonnet-5-5 |
| sonnet | c3_run | 1325 | 73 | 8 / 1 / 2 | 5 | 74 | 4588743 ent / 135586 sal | 2.53 | claude-sonnet-5-5 |
| sonnet | c3_attack | 664 | 27 | 6 / 0 / 3 | 5 | 28 | 1733920 ent / 57133 sal | 1.07 | claude-sonnet-5-5 |
| sonnet | c5_walk | 1062 | 48 | 2 / 5 / 5 | 2 | 49 | 3856648 ent / 123476 sal | 2.25 | claude-sonnet-5-5 |
| sonnet | c5_run | 1631 | 57 | 9 / 0 / 3 | 5 | 58 | 4465239 ent / 177382 sal | 3.1 | claude-sonnet-5-5 |
| sonnet | c5_attack | 1448 | 50 | 9 / 0 / 3 | 7 | 51 | 6219919 ent / 141463 sal | 2.82 | claude-sonnet-5-5 |
| opus | c1_walk | 800 | 27 | 3 / 0 / 1 | 3 | 28 | 1818024 ent / 69358 sal | 2.54 | claude-opus-5-5 |
| opus | c1_run | 1131 | 53 | 2 / 0 / 1 | 6 | 54 | 4428516 ent / 102945 sal | 4.19 | claude-opus-5-5 |
| opus | c1_attack | 1361 | 94 | 3 / 1 / 2 | 7 | 95 | 7325428 ent / 117127 sal | 5.38 | claude-opus-5-5 |
| opus | c3_walk | 2343 | 104 | 4 / 1 / 1 | 2 | 105 | 10497017 ent / 217717 sal | 8.77 | claude-opus-5-5 |
| opus | c3_run | 2335 | 120 | 5 / 2 / 1 | 7 | 61 | 11394322 ent / 212558 sal | 8.84 | claude-opus-5-5 |
| opus | c3_attack | 1501 | 64 | 3 / 0 / 1 | 11 | 65 | 7937438 ent / 130134 sal | 5.84 | claude-opus-5-5 |
| opus | c5_walk | 1832 | 76 | 2 / 0 / 2 | 2 | 77 | 8698296 ent / 173754 sal | 7.06 | claude-opus-5-5 |
| opus | c5_run | 1814 | 57 | 5 / 1 / 1 | 4 | 58 | 5881482 ent / 176128 sal | 6.59 | claude-opus-5-5 |
| opus | c5_attack | 2259 | 49 | 4 / 3 / 2 | 3 | 50 | 6041760 ent / 224843 sal | 7.78 | claude-opus-5-5 |
| fable | c1_walk | 841 | 28 | 2 / 1 / 1 | 2 | 29 | 1958923 ent / 69916 sal | 4.85 | claude-fable-5-2 |
| fable | c1_run | 766 | 19 | 2 / 0 / 1 | 2 | 20 | 1187135 ent / 66209 sal | 4.5 | claude-fable-5-2 |
| fable | c1_attack | 1181 | 28 | 2 / 2 / 1 | 2 | 29 | 1458354 ent / 106659 sal | 6.67 | claude-fable-5-2 |
| fable | c3_walk | 1807 | 37 | 5 / 0 / 1 | 4 | 38 | 4461541 ent / 155035 sal | 10.33 | claude-fable-5-2 |
| fable | c3_run | 1795 | 54 | 1 / 2 / 1 | 6 | 55 | 5591884 ent / 162776 sal | 11.16 | claude-fable-5-2 |
| fable | c3_attack | 1622 | 49 | 3 / 1 / 1 | 3 | 50 | 5767777 ent / 140551 sal | 10.13 | claude-fable-5-2 |
| fable | c5_walk | 1963 | 55 | 2 / 1 / 1 | 2 | 56 | 6404492 ent / 180355 sal | 12.34 | claude-fable-5-2 |
| fable | c5_run | 1403 | 28 | 4 / 2 / 1 | 3 | 29 | 2014825 ent / 117236 sal | 7.46 | claude-fable-5-2 |
| fable | c5_attack | 2383 | 85 | 5 / 0 / 3 | 6 | 88 | 5865756 ent / 210619 sal | 14.31 | claude-fable-5-2 |

## Juicio visual (Claude, mirando clips y hojas)

- `fable/c1_attack`: **bueno** — embestida de cabeza con buena anticipación
- `fable/c1_run`: **mediocre** — 2 m/s con energía, pero las patas medias se doblan en nudo sobre el cuerpo
- `fable/c1_walk`: **bueno** — trípode con buena elevación de patas, natural
- `fable/c3_attack`: **mediocre** — golpe amplio, pero el brazo atraviesa la cabeza en la anticipación
- `fable/c3_run`: **roto** — galope a 5 m/s con patas delanteras en S, como de goma, y cascos que se dan la vuelta
- `fable/c3_walk`: **bueno** — paso más rápido (0,93 m/s) y natural, con brazos
- `fable/c5_attack`: **bueno** — se yergue y aplasta con los dos puños; sale un poco del encuadre arriba
- `fable/c5_run`: **mediocre** — trote rápido, extremidades blandas
- `fable/c5_walk`: **mediocre** — la mejor del gorila en cifras, pero brazos de goma
- `gpt/c1_attack`: **mediocre** — golpe de pata delantera pequeño, anticipación justa (18 %)
- `gpt/c1_run`: **bueno** — trípode rápido y coherente, sin enredos
- `gpt/c1_walk`: **bueno** — trípode limpio y plantado, pero tímido: 0,14 m/s y pasos muy cortos
- `gpt/c3_attack`: **mediocre** — puñetazo correcto pero pequeño para el cuerpo
- `gpt/c3_run`: **bueno** — trote coherente; brazos poco expresivos
- `gpt/c3_walk`: **bueno** — paso de 4 tiempos correcto, lento (0,28 m/s), brazos casi quietos
- `gpt/c5_attack`: **mediocre** — embestida con los dos brazos al frente, legible pero rígida
- `gpt/c5_run`: **mediocre** — trote sobre nudillos, resbala 2,6 cm/paso (bandera)
- `gpt/c5_walk`: **mediocre** — marcha sobre nudillos coherente; la malla del gorila (paredes dobles) se ve gomosa en todos
- `opus/c1_attack`: **bueno** — embestida de cabeza clara: se recoge, golpea y vuelve
- `opus/c1_run`: **bueno** — trípode a 1,5 m/s, rígido pero limpio
- `opus/c1_walk`: **bueno** — trípode limpio, algo rígido de cuerpo
- `opus/c3_attack`: **bueno** — se encabrita, sube el brazo y descarga: lo más legible del centauro
- `opus/c3_run`: **bueno** — galope transverso con buena amplitud (bandera de tirón leve)
- `opus/c3_walk`: **bueno** — paso de 4 tiempos con balanceo de brazos
- `opus/c5_attack`: **roto** — golpe pequeño; el brazo se estira como goma y sale un hilo de malla hasta el suelo
- `opus/c5_run`: **roto** — galope en el que brazos y piernas se atraviesan entre sí y se doblan como goma
- `opus/c5_walk`: **mediocre** — secuencia lateral, resbala 3 cm/paso (bandera), brazos gomosos
- `sonnet/c1_attack`: **mediocre** — pinchazo de pata delantera, con tirones en el impacto
- `sonnet/c1_run`: **mediocre** — patas delanteras recogidas bajo la cabeza y tirones de un cuadro (bandera)
- `sonnet/c1_walk`: **bueno** — trípode claro, pies fijos en la cuadrícula, cuerpo bajo y estable
- `sonnet/c3_attack`: **mediocre** — gran alcance, pero el torso se dobla hacia atrás y el brazo atraviesa la cabeza
- `sonnet/c3_run`: **mediocre** — trote correcto, pero la caña delantera se curva en gancho
- `sonnet/c3_walk`: **mediocre** — secuencia lateral correcta, pero una caña delantera se retuerce en espiral en un cuadro
- `sonnet/c5_attack`: **bueno** — se yergue y descarga los dos puños: dramático y claro (tirón en la bandera)
- `sonnet/c5_run`: **mediocre** — medio galope con tirones; extremidades se cruzan
- `sonnet/c5_walk`: **mediocre** — secuencia diagonal correcta, pies que resbalan 2,5 cm/paso (bandera)

## Coste de GPT a precio de lista (añadido 6/12/2026)
Registros de Codex (9 tareas): entrada 11 031 855 tokens (10 726 656 en caché, 305 199 sin caché), salida 67 506. Precio oficial gpt-6.1-terra, Standard, contexto corto (developers.openai.com/api/docs/pricing, 6/12/2026): 1,00 / 0,05 / 5,00 USD por millón (entrada / caché / salida). **Total ≈ 1,18 USD** (≈ 2,19 USD si todo fuera contexto largo).
