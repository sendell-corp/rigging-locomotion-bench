import bpy, math
from mathutils import Vector, Matrix

scene = bpy.context.scene
scene.render.fps = 24
rig = bpy.data.objects['rig']
bpy.context.view_layer.objects.active = rig
rig.animation_data_clear()
for pb in rig.pose.bones:
    pb.rotation_mode = 'QUATERNION'
    pb.location = (0, 0, 0)
    pb.rotation_quaternion = (1, 0, 0, 0)
    pb.scale = (1, 1, 1)

N = 16
speed = 1.5
duty = 0.5
# The diagonal pairs touch together; each target travels backwards at exactly
# the forward speed while planted, then returns along a lifted swing arc.
limbs = [('thigh.L','shin.L','foot.L',0.5,0.18),
         ('thigh.R','shin.R','foot.R',0.0,0.18),
         ('upper_arm.L','forearm.L','hand.L',0.0,0.16),
         ('upper_arm.R','forearm.R','hand.R',0.5,0.16)]
helpers = []
for upper, lower, end, phase, height in limbs:
    target = bpy.data.objects.new('temporary_target_' + end, None)
    scene.collection.objects.link(target)
    helpers.append(target)
    constraint = rig.pose.bones[lower].constraints.new('IK')
    constraint.target = target
    constraint.chain_count = 2
    constraint.use_stretch = False

samples = []
for i in range(N + 1):
    t = (i % N) / N
    root = rig.pose.bones['root']
    root.location = (0, 0, 0)
    # Pose bone locations are in bone-local coordinates: convert body-space motion.
    body_shift = Vector((0.0,
                         0.0, -0.16))
    root.location = rig.data.bones['root'].matrix_local.to_3x3().inverted() @ body_shift
    for (upper, lower, end, phase, height), target in zip(limbs, helpers):
        u = (t + phase) % 1.0
        travel = speed * (N / 24) * duty
        if u < duty:
            dy = -travel / 2 + travel * u / duty
            lift = 0.0
        else:
            v = (u - duty) / (1 - duty)
            s = max(0.0, min(1.0, (v - 0.125) / 0.75))
            ease = s * s * (3 - 2 * s)
            slope = speed * (N / 24) * (1 - duty)
            dy = travel / 2 + slope * v - (travel + slope) * ease
            lift = height * math.sin(math.pi * v) ** 1.5
        target.location = rig.data.bones[end].head_local + Vector((0,dy,lift))
    bpy.context.view_layer.update()
    deps = bpy.context.evaluated_depsgraph_get()
    ev = rig.evaluated_get(deps)
    matrices = {name: ev.pose.bones[name].matrix.copy() for upper, lower, end, phase, height in limbs for name in (upper,lower,end)}
    samples.append((root.location.copy(), matrices, [ob.location.copy() for ob in helpers]))

for pb in rig.pose.bones:
    for c in list(pb.constraints):
        if c.type == 'IK' and c.target in helpers:
            pb.constraints.remove(c)
for ob in helpers:
    bpy.data.objects.remove(ob, do_unlink=True)

rig.animation_data_create()
action = bpy.data.actions.new('run')
rig.animation_data.action = action
action.use_frame_range = True
action.frame_start = 1
action.frame_end = 1 + N
action['speed_mps'] = speed

for i, (root_loc, matrices, targets) in enumerate(samples):
    f = i + 1
    scene.frame_set(f)
    root = rig.pose.bones['root']
    root.location = root_loc
    root.keyframe_insert('location', frame=f, group='root')
    bpy.context.view_layer.update()
    for (upper, lower, end, phase, height), target in zip(limbs, targets):
        for name in (upper,lower):
            pb = rig.pose.bones[name]
            pb.matrix = matrices[name]
            pb.keyframe_insert('rotation_quaternion', frame=f, group=name)
            bpy.context.view_layer.update()
        # Keep palms and soles level throughout, so planted patches do not rotate.
        pb = rig.pose.bones[end]
        mat = rig.data.bones[end].matrix_local.copy()
        mat.translation = target
        pb.matrix = mat
        pb.keyframe_insert('rotation_quaternion', frame=f, group=end)
        pb.keyframe_insert('location', frame=f, group=end)
        bpy.context.view_layer.update()

for fc in action.fcurves:
    for kp in fc.keyframe_points:
        kp.interpolation = 'LINEAR'
scene.frame_start = 1
scene.frame_end = N
scene.frame_set(1)
