# Task A · Animate a strange creature — this task: `{ACTION}`

Benchmark «rigging & locomotion» v2, animation track. Same brief for every contestant.

This folder contains:
- `rig.blend` — a rigged creature (armature object `rig`, skinned mesh `body`, 24 fps, Blender 4.2). The rig is fixed: do not change it.
- `ficha.json` — fact sheet: size, facing (forward = −Y, left = +X, up = +Z, ground plane z = 0), root bone, the bone chain
  of every leg and arm, which bones are feet/hands, and the bones tracked as strikers in the attack.

## What to deliver
`anim_script.py`: a Blender 4.2 Python script that, when run from this folder as

    blender -b rig.blend -P anim_script.py

creates on the armature `rig` ONE Action named exactly **`{ACTION}`**, assigned to `rig.animation_data.action`, at 24 fps:

- **walk** — an in-place looping walk cycle.
- **run** — an in-place looping run cycle (faster than a walk; a flight phase is allowed).
- **attack** — one clear strike with anticipation (wind-up), hit and recovery, returning to the start pose. The creature
  attacks in place.

This task asks only for `{ACTION}`.

## Rules
1. Loop: `action.use_frame_range = True`, `action.frame_start = 1`, `action.frame_end = 1 + N`, and the pose at frame
   `1 + N` must equal frame 1 (the harness plays frames 1..N in a loop; for the attack too).
2. walk/run are **in place**: the root has no net horizontal travel over the cycle. Declare the stride speed as a custom
   property `action["speed_mps"]` (metres per second). The harness moves the armature object forward (−Y) at exactly that
   speed. Feet that are on the ground must **not slide** when moved at that speed. For the attack set `speed_mps = 0`.
3. Animate only bone transforms (location / rotation / scale of the pose bones) of the given rig. You may build with
   constraints (IK etc.), helper bones or helper objects, but **bake** the result into keyframes: before measuring and
   rendering, the harness deletes all constraints, drivers and animation curves that are not pose-bone curves. Do not change
   the rest pose, the existing bones, the weights or the mesh.
4. No ground penetration (ground z = 0), no floating, the loop closes, no pops.
5. Plausible motion for the body plan: e.g. the bug alternates tripods; the centaur coordinates its four legs and swings
   its arms; the gorilla knuckle-walks (hands on the ground) or walks upright. Weight, balance and timing matter.

## Tools (run from this folder; every call counts as 1 run; at most 12 runs and 30 minutes in total)
- `../herramientas/look.sh [--huesos] [--cuadros 1,5,9,...]` — **LOOK**. Runs your current `anim_script.py` on a fresh copy
  of `rig.blend` and renders a contact sheet `look/{ACTION}_sheet.png` (1800×1080): rows 1–2 = side view from the creature's
  left, fixed camera, the creature moving at your declared speed over a 25 cm checker grid; rows 3–4 = front 3/4 view that
  follows the creature; 10 frames spread over the cycle (or the frames you pass with `--cuadros`); clay shading;
  `--huesos` draws the bones in red. It also prints the metrics below. Open the PNG with your image-viewing tool and
  inspect it.
- `../herramientas/measure.sh` — runs your current script and prints the metrics only (also in
  `measure/metricas_{ACTION}.txt`): foot sliding per step, ground penetration, frames with nothing touching the ground,
  loop closure, one-frame pops, centre of mass over the support polygon, gait phase pattern, and for the attack the
  strike travel, anticipation, speed peaks and recovery, with flags.
- `../herramientas/bpy.sh script.py [-- args]` — runs any Python script in headless Blender 4.2 with `rig.blend` open (for
  example to inspect bones); files it writes in this folder come back.

Blender runs on another machine with a copy of this folder; results come back here.

## How it is judged
The harness re-runs `anim_script.py` in a clean folder (only `rig.blend`, `ficha.json` and your script) and measures the
action: foot sliding (cm per step), ground penetration and floating, loop closure, pops, centre of mass over the support
polygon, gait coordination against plausible patterns for this body plan, and for the attack: strike travel,
anticipation, a single clear strike and the return to the start pose. People will also watch the rendered clips side by
side with other contestants. There are no other instructions or metrics.

Work only inside this folder. No internet, no other 3D programs.
