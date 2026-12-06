import bpy
from mathutils import Quaternion, Vector
from math import radians

scene = bpy.context.scene
scene.render.fps = 24
scene.render.fps_base = 1.0
rig = bpy.data.objects['rig']
if rig.animation_data:
    rig.animation_data_clear()
for action in list(bpy.data.actions):
    bpy.data.actions.remove(action)
for bone in rig.pose.bones:
    bone.rotation_mode = 'QUATERNION'
    bone.location = (0, 0, 0)
    bone.rotation_quaternion = (1, 0, 0, 0)
    bone.scale = (1, 1, 1)
action = bpy.data.actions.new('attack')
rig.animation_data_create()
rig.animation_data.action = action
action.use_frame_range = True
action.frame_start = 1
action.frame_end = 57
action['speed_mps'] = 0.0
scene.frame_start = 1
scene.frame_end = 57

# Rotations are expressed about the anatomical (armature-space) axes, and
# converted into each bone's own rest-space basis before keying.
def rotate(name, angles, frame):
    p = rig.pose.bones[name]
    basis = p.bone.matrix_local.to_3x3().inverted()
    q = Quaternion()
    for axis, degrees in zip(((1, 0, 0), (0, 1, 0), (0, 0, 1)), angles):
        q @= Quaternion((basis @ Vector(axis)).normalized(), radians(degrees))
    p.rotation_quaternion = q
    p.keyframe_insert(data_path='rotation_quaternion', frame=frame, group=name)

# Guard, coil, explosive extension, follow-through, and a measured recovery.
# The horse body and all four legs are the stable support for the punch.
frames = [1, 9, 16, 20, 24, 27, 31, 40, 49, 57]
poses = {
#                         guard       gather      coil         launch      impact       settle       hold       withdraw      return       guard
 'torso1':        [(0,0,0), (-2,0,-2), (-4,0,-5), (-2,0,0), (5,0,5), (4,0,4), (3,0,3), (0,0,0), (0,0,0), (0,0,0)],
 'torso2':        [(0,0,0), (-2,0,-3), (-4,0,-7), (-2,0,-1), (6,0,8), (5,0,6), (3,0,4), (0,0,0), (0,0,0), (0,0,0)],
 'torso3':        [(0,0,0), (-2,0,-3), (-4,0,-7), (-2,0,-1), (5,0,8), (4,0,6), (3,0,4), (0,0,0), (0,0,0), (0,0,0)],
 'clavicle.R':    [(0,0,0), (0,0,-3), (0,0,-7), (0,0,0), (0,0,9), (0,0,7), (0,0,5), (0,0,0), (0,0,0), (0,0,0)],
 'arm_upper.R':   [(-32,0,-5), (-10,0,-8), (18,0,-12), (-25,0,-8), (-100,0,0), (-95,0,0), (-91,0,0), (-42,0,-4), (-32,0,-5), (-32,0,-5)],
 'arm_lower.R':   [(-62,0,0), (-75,0,0), (-105,0,0), (-78,0,0), (-4,0,0), (-8,0,0), (-13,0,0), (-53,0,0), (-62,0,0), (-62,0,0)],
 'hand.R':        [(10,0,0), (10,0,0), (15,0,0), (5,0,0), (0,0,0), (0,0,0), (2,0,0), (8,0,0), (10,0,0), (10,0,0)],
 'clavicle.L':    [(0,0,0), (0,0,1), (0,0,3), (0,0,0), (0,0,-3), (0,0,-2), (0,0,-2), (0,0,0), (0,0,0), (0,0,0)],
 'arm_upper.L':   [(-25,0,8), (-28,0,9), (-32,0,10), (-33,0,10), (-38,0,12), (-37,0,12), (-35,0,11), (-29,0,9), (-25,0,8), (-25,0,8)],
 'arm_lower.L':   [(-55,0,0), (-58,0,0), (-60,0,0), (-60,0,0), (-55,0,0), (-55,0,0), (-55,0,0), (-56,0,0), (-55,0,0), (-55,0,0)],
 'neck1':         [(0,0,0), (1,0,2), (2,0,4), (0,0,2), (-3,0,-4), (-3,0,-4), (-2,0,-3), (0,0,0), (0,0,0), (0,0,0)],
 'head':          [(0,0,0), (1,0,1), (2,0,3), (0,0,1), (-2,0,-3), (-2,0,-3), (-1,0,-2), (0,0,0), (0,0,0), (0,0,0)],
 'tail1':         [(0,0,0), (0,0,-2), (0,0,-5), (0,0,-4), (0,0,4), (0,0,6), (0,0,6), (0,0,2), (0,0,0), (0,0,0)],
 'tail2':         [(0,0,0), (0,0,-2), (0,0,-4), (0,0,-5), (0,0,2), (0,0,5), (0,0,7), (0,0,3), (0,0,0), (0,0,0)],
}
for name, values in poses.items():
    for frame, angles in zip(frames, values):
        rotate(name, angles, frame)
for curve in action.fcurves:
    for key in curve.keyframe_points:
        key.interpolation = 'BEZIER'
        key.handle_left_type = 'AUTO_CLAMPED'
        key.handle_right_type = 'AUTO_CLAMPED'
