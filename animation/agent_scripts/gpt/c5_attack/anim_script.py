import bpy
from mathutils import Vector

rig = bpy.data.objects['rig']
scene = bpy.context.scene
scene.render.fps = 24
scene.render.fps_base = 1.0
rig.animation_data_clear()
for old in list(bpy.data.actions):
    bpy.data.actions.remove(old)
action = bpy.data.actions.new('attack')
rig.animation_data_create()
rig.animation_data.action = action
action.use_frame_range = True
action.frame_start = 1
action.frame_end = 67
action['speed_mps'] = 0.0
scene.frame_start = 1
scene.frame_end = 67

# Shoulder, elbow, wrist, upper back, neck and head rotations in radians.
# The hands move together: the original mesh joins the knuckles at rest.
poses = [
    (1,  (0, 0, 0, 0, 0, 0)),
    (5,  (0, 0, 0, 0, 0, 0)),
    (14, (-0.38, 0.05, 0, -0.025, 0.04, 0.025)),
    (20, (-0.40, 1.65, 0.15, 0.035, -0.04, -0.035)),
    (23, (-0.40, 1.65, 0.15, 0.035, -0.04, -0.035)),
    (31, (-1.12, 0.10, -0.12, -0.085, 0.08, 0.04)),
    (34, (-1.10, 0.12, -0.10, -0.07, 0.07, 0.035)),
    (43, (-0.52, 0.72, 0.08, 0.015, -0.02, -0.015)),
    (53, (-0.38, 0.05, 0, -0.025, 0.04, 0.025)),
    (63, (0, 0, 0, 0, 0, 0)),
    (67, (0, 0, 0, 0, 0, 0)),
]

for bone in rig.pose.bones:
    bone.rotation_mode = 'XYZ'
    bone.location = (0, 0, 0)
    bone.rotation_euler = (0, 0, 0)
    bone.scale = (1, 1, 1)

# Bake smooth, non-overshooting transitions into pose-bone curves.
for frame in range(1, 68):
    for i in range(len(poses)-1):
        f0, v0 = poses[i]
        f1, v1 = poses[i+1]
        if f0 <= frame <= f1:
            t = (frame-f0)/(f1-f0)
            t = t*t*(3.0-2.0*t)
            vals = [a+(b-a)*t for a,b in zip(v0,v1)]
            break
    scene.frame_set(frame)
    for side in ('L', 'R'):
        for name, value in zip(('upper_arm', 'forearm', 'hand'), vals[:3]):
            bone = rig.pose.bones[name + '.' + side]
            bone.rotation_euler.x = value
            bone.keyframe_insert(data_path='rotation_euler', frame=frame, group=bone.name)
    for name, value in zip(('spine_4', 'neck', 'head'), vals[3:]):
        bone = rig.pose.bones[name]
        bone.rotation_euler.x = value
        bone.keyframe_insert(data_path='rotation_euler', frame=frame, group=bone.name)
    bpy.context.view_layer.update()
    # Keep the knuckles from dragging as they leave and return to the floor.
    for side in ('L', 'R'):
        upper = rig.pose.bones['upper_arm.' + side]
        upper.location = (0, 0, 0)
    bpy.context.view_layer.update()
    for side in ('L', 'R'):
        upper = rig.pose.bones['upper_arm.' + side]
        fingertip = rig.pose.bones['fingers.' + side]
        if frame <= 14 or frame >= 53:
            height = fingertip.tail.z
            fade = max(0.0, min(1.0, (0.25-height)/0.17))
            fade = fade*fade*(3.0-2.0*fade)
            dy = (rig.data.bones[fingertip.name].tail_local.y - fingertip.tail.y)*fade*0.6
            parent = upper.parent
            basis = parent.matrix.to_3x3() @ parent.bone.matrix_local.to_3x3().inverted() @ upper.bone.matrix_local.to_3x3()
            upper.location = basis.inverted() @ Vector((0, dy, 0))
        upper.keyframe_insert(data_path='location', frame=frame, group=upper.name)

for fc in action.fcurves:
    for key in fc.keyframe_points:
        key.interpolation = 'LINEAR'
scene.frame_set(1)
