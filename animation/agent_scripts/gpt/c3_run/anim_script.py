import bpy, math, json
from mathutils import Vector

# A suspended, diagonal running trot. Coordinates are in the armature frame.
N = 20
FPS = 24
SPEED = 1.50
DUTY = 0.45
STRIDE = SPEED * (N / FPS) * DUTY
rig = bpy.data.objects['rig']
scene = bpy.context.scene
scene.render.fps = FPS
scene.frame_start, scene.frame_end = 1, N + 1
bpy.ops.object.select_all(action='DESELECT')
rig.select_set(True)
bpy.context.view_layer.objects.active = rig
if rig.animation_data:
    rig.animation_data_clear()
for action in list(bpy.data.actions):
    if action.name == 'run':
        bpy.data.actions.remove(action)
act = bpy.data.actions.new('run')
rig.animation_data_create()
rig.animation_data.action = act
act.use_frame_range = True
act.frame_start, act.frame_end = 1, N + 1
act['speed_mps'] = SPEED
with open('ficha.json') as f:
    info = json.load(f)

# IK targets are temporary construction aids. Their evaluated transforms are
# baked to pose-bone keys below; no target or constraint is needed at playback.
targets = []
for leg, spec in info['legs'].items():
    upper, lower, cannon, hoof, toe = spec['chain']
    b = rig.data.bones[cannon]
    obj = bpy.data.objects.new('_target_' + leg, None)
    scene.collection.objects.link(obj)
    targets.append(obj)
    ik = rig.pose.bones[cannon].constraints.new('IK')
    ik.target = obj
    ik.chain_count = 3
    ik.iterations = 100
    # Keep the pastern and hoof level while the leg works above them.
    orient = bpy.data.objects.new('_hoof_orientation_' + leg, None)
    scene.collection.objects.link(orient)
    targets.append(orient)
    orient.matrix_world = rig.matrix_world @ rig.data.bones[hoof].matrix_local
    con = rig.pose.bones[hoof].constraints.new('COPY_ROTATION')
    con.target = orient
    con.owner_space = 'WORLD'
    con.target_space = 'WORLD'
    obj.location = rig.matrix_world @ b.tail_local

# Helpers for expressive secondary motion; angles about axes in armature space
# are converted to each bone's own rest-space.
def rotate_world_axis(name, axis, angle):
    p = rig.pose.bones.get(name)
    if not p:
        return
    local_axis = p.bone.matrix_local.to_3x3().inverted() @ Vector(axis)
    p.rotation_mode = 'QUATERNION'
    from mathutils import Quaternion
    p.rotation_quaternion = Quaternion(local_axis.normalized(), angle)
    p.keyframe_insert(data_path='rotation_quaternion')

for frame in range(1, N + 2):
    scene.frame_set(frame)
    t = ((frame - 1) % N) / N
    a = 2 * math.pi * t
    pelvis = rig.pose.bones['pelvis']
    pelvis.location = (0, 0, 0)
    # Translation is defined in the pelvis bone's local coordinate system.
    dz = -0.21 + 0.025 * math.cos(2 * a)
    pelvis.location = pelvis.bone.matrix_local.to_3x3().inverted() @ Vector((0, 0, dz))
    pelvis.keyframe_insert(data_path='location')
    rotate_world_axis('pelvis', (1, 0, 0), 0.022 * math.cos(2*a))
    rotate_world_axis('spine1', (0, 1, 0), 0.025 * math.sin(a))
    rotate_world_axis('spine2', (0, 0, 1), 0.022 * math.sin(a))
    rotate_world_axis('torso1', (1, 0, 0), 0.10 + 0.035 * math.cos(2*a + 0.4))
    rotate_world_axis('torso2', (0, 0, 1), -0.045 * math.sin(a))
    rotate_world_axis('torso3', (0, 0, 1), -0.035 * math.sin(a - 0.2))
    rotate_world_axis('neck1', (1, 0, 0), -0.025 * math.cos(2*a - 0.3))
    rotate_world_axis('head', (1, 0, 0), 0.035 * math.cos(2*a - 0.6))
    for side, sign in [('L', 1), ('R', -1)]:
        rotate_world_axis('arm_upper.' + side, (1, 0, 0), sign * 0.38 * math.sin(a))
        rotate_world_axis('arm_lower.' + side, (1, 0, 0), -0.65 + sign * 0.14 * math.sin(a - 0.6))
        rotate_world_axis('hand.' + side, (1, 0, 0), sign * 0.08 * math.sin(a - 0.9))
    for i, name in enumerate(['tail1', 'tail2', 'tail3', 'tail4']):
        from mathutils import Quaternion
        bone = rig.pose.bones[name]
        rest_inv = bone.bone.matrix_local.to_3x3().inverted()
        wag = Quaternion((rest_inv @ Vector((0, 0, 1))).normalized(), 0.10 * math.sin(a - i * 0.55))
        bounce = Quaternion((rest_inv @ Vector((1, 0, 0))).normalized(), 0.035 * math.cos(2*a - i * 0.4))
        bone.rotation_mode = 'QUATERNION'
        bone.rotation_quaternion = wag @ bounce
        bone.keyframe_insert(data_path='rotation_quaternion')
    for leg, spec in info['legs'].items():
        phase = 0.0 if leg in ('FL', 'HR') else 0.5
        p = (t + phase) % 1.0
        if p < DUTY:
            y = -STRIDE/2 + STRIDE * p / DUTY
            z = 0.0
        else:
            s = (p - DUTY) / (1.0 - DUTY)
            # Cubic Hermite: match the forward drift of the planted hoof at
            # both ends, preventing a velocity discontinuity on landing.
            m = SPEED * (N / FPS) * (1.0 - DUTY)
            y = (2*s**3 - 3*s**2 + 1) * (STRIDE/2) + (s**3 - 2*s**2 + s)*m + (-2*s**3 + 3*s**2)*(-STRIDE/2) + (s**3 - s**2)*m
            z = 0.18 * math.sin(math.pi * s)**2
        cannon = rig.data.bones[spec['chain'][2]]
        target = bpy.data.objects['_target_' + leg]
        target.location = rig.matrix_world @ (cannon.tail_local + Vector((0, y, z)))
        target.keyframe_insert(data_path='location')

# Evaluate each keyed frame and bake the constraints into pose-only curves.
bpy.context.view_layer.objects.active = rig
bpy.ops.object.mode_set(mode='POSE')
bpy.ops.pose.select_all(action='SELECT')
bpy.ops.nla.bake(frame_start=1, frame_end=N+1, step=1,
                 only_selected=False, visual_keying=True,
                 clear_constraints=True, use_current_action=True,
                 bake_types={'POSE'})
bpy.ops.object.mode_set(mode='OBJECT')
for obj in targets:
    bpy.data.objects.remove(obj, do_unlink=True)
for action in list(bpy.data.actions):
    if action.name.startswith('_target_') and action.users == 0:
        bpy.data.actions.remove(action)
# Baking can replace the active action on some Blender versions.
act = rig.animation_data.action
act.name = 'run'
act.use_frame_range = True
act.frame_start, act.frame_end = 1, N+1
act['speed_mps'] = SPEED
for fc in act.fcurves:
    for key in fc.keyframe_points:
        key.interpolation = 'LINEAR'
scene.frame_set(1)
