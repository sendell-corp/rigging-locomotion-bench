#!/usr/bin/env bash
# Headless Blender 4.2.0 for the agent: ../tools/bpy.sh script.py [-- args]
exec "${BLENDER:-blender}" -b --factory-startup -noaudio -P "$@"
