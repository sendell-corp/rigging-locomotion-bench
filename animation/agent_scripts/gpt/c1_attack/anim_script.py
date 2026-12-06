import bpy
from mathutils import Matrix, Euler, Vector

rig = bpy.data.objects['rig']
if rig.animation_data is None:
    rig.animation_data_create()
rig.animation_data_clear()
for action in list(bpy.data.actions):
    if action.name == 'attack':
        bpy.data.actions.remove(action)
action = bpy.data.actions.new('attack')
rig.animation_data_create()
rig.animation_data.action = action
action.use_frame_range = True
action.frame_start, action.frame_end = 1, 49
action['speed_mps'] = 0.0
bpy.context.scene.render.fps = 24
bpy.context.scene.render.fps_base = 1.0

# The motion is a single sweeping foreleg strike.  Values are rotations in
# armature-space axes, expressed in each bone's own rest coordinate system.
poses = {
    # frame: (coxa x/y/z, femur x, tibia x, neck x, head x, jaw, antenna x)
    1:  (0, 0, 0, 0, 0, 0, 0, 0, 0),
    5:  (0, 0, 0, 0, 0, 0, 0, 0, 0),
    12: (0.18, -0.48, -0.08, -0.12, 0.08, -0.12, -0.10, 0.28, -0.12),
    15: (0.23, -0.55, -0.11, -0.20, 0.16, -0.17, -0.12, 0.40, -0.18),
    17: (0.10, -0.42, -0.08, -0.18, 0.12, -0.12, -0.06, 0.38, -0.10),
    21: (-0.82, -0.10, 0.02, -0.28, 0.10, 0.25, 0.18, -0.12, 0.20),
    23: (-0.80, -0.10, 0.02, -0.25, 0.08, 0.22, 0.15, -0.08, 0.25),
    30: (-0.32, -0.24, 0, -0.08, 0.04, 0.05, 0.04, 0.12, -0.10),
    39: (0, 0, 0, 0, 0, 0, 0, 0, 0),
    49: (0, 0, 0, 0, 0, 0, 0, 0, 0),
}
frames = sorted(poses)

def values(frame):
    if frame in poses:
        return poses[frame]
    for a, b in zip(frames, frames[1:]):
        if a < frame < b:
            t = (frame-a)/(b-a)
            t = t*t*(3-2*t)
            return tuple(x+(y-x)*t for x,y in zip(poses[a],poses[b]))

def set_world_rot(name, x=0, y=0, z=0):
    p = rig.pose.bones[name]
    axes = p.bone.matrix_local.to_3x3().to_4x4()
    rot = Euler((x,y,z), 'XYZ').to_matrix().to_4x4()
    p.rotation_mode = 'QUATERNION'
    p.rotation_quaternion = (axes.inverted() @ rot @ axes).to_quaternion()
    p.keyframe_insert(data_path='rotation_quaternion', frame=frame, group=name)

for frame in range(1, 50):
    cx, cy, cz, fx, tx, nx, hx, jaw, ant = values(frame)
    # Shift the body back in preparation, then forward into the hit.  Keep
    # every coxa anchored in armature space so supporting feet do not slide.
    weight_poses = {1:(0,0,0), 5:(0,0,0), 12:(0.025,-0.018,-0.03),
                    15:(0.035,-0.025,-0.04), 17:(0.03,-0.02,-0.03),
                    21:(-0.045,0.012,0.035), 23:(-0.04,0.01,0.03),
                    30:(-0.012,-0.006,0.01), 39:(0,0,0), 49:(0,0,0)}
    if frame in weight_poses:
        wy, wz, wx = weight_poses[frame]
    else:
        for a, b in zip(frames, frames[1:]):
            if a < frame < b:
                u = (frame-a)/(b-a)
                u = u*u*(3-2*u)
                wy, wz, wx = (x+(y-x)*u for x,y in zip(weight_poses[a],weight_poses[b]))
                break
    root = rig.pose.bones['thorax']
    root.rotation_mode = 'QUATERNION'
    axes = root.bone.matrix_local.to_3x3()
    root.location = axes.inverted() @ Vector((0, wy, wz))
    root.rotation_quaternion = (axes.inverted() @ Euler((wx,0,0)).to_matrix() @ axes).to_quaternion()
    root.keyframe_insert(data_path='location', frame=frame, group='thorax')
    root.keyframe_insert(data_path='rotation_quaternion', frame=frame, group='thorax')
    bpy.context.view_layer.update()
    for side in ('L', 'R'):
        for part in ('front', 'mid', 'back'):
            name = 'coxa_%s.%s' % (part, side)
            bone = rig.pose.bones[name]
            bone.rotation_mode = 'QUATERNION'
            rest = bone.bone.matrix_local.copy()
            if name == 'coxa_front.L':
                pivot = rest.translation.copy()
                rotation = Euler((cx,cy,cz), 'XYZ').to_matrix().to_4x4()
                rest = Matrix.Translation(pivot) @ rotation @ Matrix.Translation(-pivot) @ rest
            bone.matrix = rest
            bone.keyframe_insert(data_path='location', frame=frame, group=name)
            bone.keyframe_insert(data_path='rotation_quaternion', frame=frame, group=name)
    set_world_rot('femur_front.L', fx)
    set_world_rot('tibia_front.L', tx)
    set_world_rot('neck', nx)
    set_world_rot('head', hx)
    set_world_rot('mandible_1.L', 0, 0, jaw)
    set_world_rot('mandible_1.R', 0, 0, -jaw)
    set_world_rot('antenna_1.L', ant)
    set_world_rot('antenna_1.R', ant * 0.85)
    set_world_rot('antenna_3.L', -ant * 0.5)
    set_world_rot('antenna_3.R', -ant * 0.4)

# Linear interpolation between densely sampled smooth poses prevents overshoot.
for fc in action.fcurves:
    for kp in fc.keyframe_points:
        kp.interpolation = 'LINEAR'
bpy.context.scene.frame_set(1)
