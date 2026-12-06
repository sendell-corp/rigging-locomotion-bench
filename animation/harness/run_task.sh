#!/usr/bin/env bash
# Score one contestant script against one fixed rig (CPU Blender 4.2.0).
# usage: run_task.sh <creature 1|3|5> <walk|run|attack> <anim_script.py> <out_dir>
# Rigs: ../rigs/criatura-N_rig-*.glb  -> build once with preparar_rig.py:
#   blender -b --factory-startup -P preparar_rig.py -- ../rigs/criatura-N_rig-<author>.glb rig.blend rig.info.json
set -euo pipefail
n=$1; ac=$2; script=$3; out=$4
H=$(cd "$(dirname "$0")" && pwd)
blender -b rig.blend -P "$script" -P "$H/medir.py" -- "$ac" "$H/../fichas/criatura-$n.json" "$out" rig.info.json
