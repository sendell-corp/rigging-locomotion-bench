import bpy, math
from mathutils import Vector, Matrix

rig = bpy.data.objects['rig']
bpy.context.scene.render.fps = 24
if rig.animation_data is None:
    rig.animation_data_create()
rig.animation_data_clear()
old = bpy.data.actions.get('run')
if old:
    bpy.data.actions.remove(old)
action = bpy.data.actions.new('run')
rig.animation_data_create()
rig.animation_data.action = action
action.use_frame_range = True
N = 16
action.frame_start = 1
action.frame_end = N + 1
stride = 0.24
action['speed_mps'] = stride * 24 / (N * 0.5)

legs = []
for pos in ('front', 'mid', 'back'):
    for side in ('L', 'R'):
        names = [f'{part}_{pos}.{side}' for part in ('coxa','femur','tibia','tarsus','foot','toe')]
        bones = [rig.pose.bones[n] for n in names]
        tripod = (side == 'L') == (pos != 'mid')
        legs.append((bones, 0 if tripod else 0.5, bones[3].bone.tail_local.copy()))

for p in rig.pose.bones:
    p.rotation_mode = 'QUATERNION'

# CCD IK is solved in armature space and baked at every frame.  The short
# terminal segments retain their original orientation while the ankle travels.
def move_joint(bone, target, end):
    head = bone.head.copy()
    a = end - head
    b = target - head
    if a.length > 1e-7 and b.length > 1e-7:
        q = a.rotation_difference(b)
        m = bone.matrix.copy()
        bone.matrix = Matrix.Translation(head) @ q.to_matrix().to_4x4() @ Matrix.Translation(-head) @ m
        bpy.context.view_layer.update()

previous = {}
first_pose = {}
for step in range(8*N + 1):
    frame = step % N + 1 if step < 8*N else N + 1
    bake = step >= 7*N
    bpy.context.scene.frame_set(frame)
    for p in rig.pose.bones:
        p.matrix_basis.identity()
    t = (frame - 1) / N
    root = rig.pose.bones['thorax']
    root.location = root.bone.matrix_local.to_quaternion().inverted() @ Vector((0.0, 0.0, 0.008 * math.cos(4*math.pi*t)))
    # Subtle secondary motion gives the trunk and sensory appendages inertia.
    for name, amp, phase in [('metathorax', .018, .4), ('abdomen_1', .025, .1), ('abdomen_2', .022, -.3), ('prothorax', .018, -.2), ('head', .025, -.5)]:
        rig.pose.bones[name].rotation_quaternion = (Matrix.Rotation(amp*math.sin(2*math.pi*t+phase), 4, 'Z').to_quaternion())
    for side, sign in [('L',1), ('R',-1)]:
        for i in range(1, 5):
            p = rig.pose.bones[f'antenna_{i}.{side}']
            p.rotation_quaternion = Matrix.Rotation(sign*.045*math.sin(2*math.pi*t - i*.42), 4, 'X').to_quaternion()
    for bones, _, _ in legs:
        for p in bones[:4]:
            if p.name in previous:
                p.rotation_quaternion = previous[p.name]
    bpy.context.view_layer.update()
    for bones, phase, rest_tip in legs:
        u = (t + phase) % 1.0
        if u < .5:
            # During stance the body advances by exactly this amount in -Y.
            dy = -stride/2 + stride*(u/.5)
            dz = 0.0
        else:
            v = (u-.5)/.5
            dy = stride * (0.5 + v - 6*v*v + 4*v*v*v)
            dz = .10 * math.sin(math.pi*v)**2
        target = rest_tip + Vector((0, dy, dz + .001))
        # Cyclic coordinate descent on femur, tibia, and tarsus.
        for iteration in range(28):
            for j in (3, 2, 1, 0):
                move_joint(bones[j], target, bones[3].tail.copy())
        # Keep the two small toes aligned with the ground, independent of IK.
        for p in bones[4:]:
            m = p.matrix.copy()
            rest_rot = p.bone.matrix_local.to_quaternion().to_matrix().to_4x4()
            rest_rot.translation = m.translation
            p.matrix = rest_rot
            bpy.context.view_layer.update()
    previous = {p.name: p.rotation_quaternion.copy() for bones, _, _ in legs for p in bones[:4]}
    if bake:
        for p in rig.pose.bones:
            if frame == 1:
                first_pose[p.name] = (p.rotation_quaternion.copy(), p.location.copy())
            elif frame == N + 1:
                p.rotation_quaternion, p.location = first_pose[p.name]
            p.keyframe_insert(data_path='rotation_quaternion', frame=frame, group=p.name)
            if p == root:
                p.keyframe_insert(data_path='location', frame=frame, group=p.name)
for fc in action.fcurves:
    for k in fc.keyframe_points:
        k.interpolation = 'LINEAR'
bpy.context.scene.frame_set(1)
