# Reproduce

Requirements: **Blender 4.2.0** (one version for every stage), Python 3 with numpy (Blender's bundled Python works:
`<blender>/4.2/python/bin/python3.11`), **Node ≥ 22.6** (runs `.ts` with type stripping) and, for the physics,
`npm install` inside `contraste/` (installs `jolt-physics` 1.1.1). A GPU is only needed for UniRig and for EEVEE renders.

`BL` below is `blender -b --factory-startup -noaudio -P`; run from the repository root. The harness reads its inputs
from `entradas/<mesh>/` and writes to `salidas/<mesh>/`; to use the open set as is, link or copy `test_set/` to
`entradas/`.

## 1. Inputs (already in `test_set/`)

The open set was built with `harness/preparar_v2.py` from the original CC0 files (see `THIRD_PARTY.md`), with the card
`ficha.json` of each mesh as the configuration:

```
$BL harness/preparar_v2.py -- UAL1_Standard.glb entradas/pub-humano  bases/pub-humano.json
$BL harness/preparar_v2.py -- UAL1_Standard.glb entradas/pub-4brazos bases/pub-4brazos.json
$BL harness/preparar_v2.py -- Horse.blend       entradas/pub-caballo bases/pub-caballo.json
python harness/terreno.py entradas/terrenos
```

## 2. Track R

```
# calibrate per-mesh thresholds with the artist rig (writes harness/calibracion_rig.json), BEFORE any contestant
$BL harness/metricas_rig.py -- entradas/M/rig_ref.glb entradas/M/ficha.json entradas/M/ref.npz salidas/M/r_referencia.json --calibrar
# measure any rig (GLB/FBX/.blend with an armature and a skinned mesh)
$BL harness/metricas_rig.py -- path/to/rig.glb entradas/M/ficha.json entradas/M/ref.npz salidas/M/r_<contestant>.json
# seeded defects (validation)
$BL harness/metricas_rig.py -- entradas/M/rig_ref.glb entradas/M/ficha.json entradas/M/ref.npz defectos/M/r_<defect>.json --sembrar <defect>
```

Contestant adapters used in this run:

- UniRig: `harness/unirig_config_sinflash.py`, then UniRig's own `quick_inference` pipeline (skeleton, skin, merge),
  seed 12345.
- Mesh2Motion (three steps):
  - `$BL harness/m2m_ajustar_v2.py -- entradas/M/malla.glb <template skeleton.glb> mesh2motion_markers/marcadores_a_mano.json M mesh2motion_markers/M.json human|horse ajuste.json`
  - `npx tsx harness/m2m_pesos.ts ajuste.json pesos.json single-bone` (from a folder where `../m2m-app` is a Mesh2Motion checkout)
  - `$BL harness/m2m_construir.py -- entradas/M/malla.glb ajuste.json pesos.json rig.glb`
- GPT agent: `agents/prompts/ENUNCIADO_R.md` in an empty folder holding `malla.glb` and `ficha.json`, with `agents/tools/`
  next to it. The delivered `rig_script.py` is re-run with `$BL rig_script.py` and that output is scored.
- Classic baseline: `$BL harness/base_heat.py -- entradas/M/rig_ref.glb salidas/M/base_heat/rig.glb`.

## 3. Track L

```
# a clip as world matrices per bone (from any animated GLB)
$BL harness/clip_muestrear.py -- clip.glb salidas/M/clip_X.npz
# library clips on another skeleton: the standard retarget, the same for everyone
python harness/retarget.py src.npz entradas/M/ref.npz harness/mapa_retarget.json M salidas/M/clip_X.npz
# kinematic metrics + export for physics (add --en-sitio for in-place cycles)
python harness/loco.py entradas/M/ref.npz entradas/M/ficha.json salidas/M/clip_X.npz <recto|giro|rampa|escalera|irregular> salidas/M/l_X_<route>
# physics (deterministic: it runs twice and compares the hashes)
cd harness && node fisica.ts ../salidas/M/l_X_<route>/fisica_entrada.json ../salidas/M/l_X_<route>/fisica.json
```

`harness/correr_l.py <jobs.json>` chains both and applies the "physics not evaluated above 10 cm of penetration" rule.
Seeded defects are passed with `--sembrar deslizar3|penetrar2|flotar5|arrastre3|inclinar15|ladear12`.
The procedural reference is `harness/ref_procedural.py`.

## 4. Tables and clips

```
python harness/tabla.py .            # resultados/*.csv, tablas.json, TABLAS.md (the published copies are in results/)
python harness/correr_render.py list.json   # identical EEVEE renders (same camera, light and terrain for everyone)
```
