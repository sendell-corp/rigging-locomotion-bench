#!/usr/bin/env bash
# 4 views of a GLB with the bones in red: ../tools/render4.sh file.glb outdir [frame]
D=$(cd "$(dirname "$0")" && pwd)
exec "${BLENDER:-blender}" -b --factory-startup -noaudio -P "$D/render4.py" -- "$@"
