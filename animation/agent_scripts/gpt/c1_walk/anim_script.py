import bpy
import math
from mathutils import Matrix, Vector

# A planted tripod supports the body while the other three feet return forward.
rig = bpy.data.objects['rig']
scene = bpy.context.scene
scene.render.fps = 24
scene.render.fps_base = 1.0
if rig.animation_data:
    rig.animation_data_clear()
for action in list(bpy.data.actions):
    bpy.data.actions.remove(action)
action = bpy.data.actions.new('walk')
rig.animation_data_create()
rig.animation_data.action = action
N = 40
stance = 0.60
speed = 0.14
action.use_frame_range = True
action.frame_start = 1
action.frame_end = N + 1
action['speed_mps'] = speed
scene.frame_start = 1
scene.frame_end = N + 1

bones = rig.pose.bones
for pb in bones:
    pb.rotation_mode = 'QUATERNION'

legs = []
for side in ('L', 'R'):
    for index, part in enumerate(('front', 'mid', 'back')):
        names = [f'{name}_{part}.{side}' for name in ('femur', 'tibia', 'tarsus')]
        femur, tibia, tarsus = [bones[n] for n in names]
        # Store the reference ankle and the original plane of the knee.
        start = femur.bone.head_local.copy()
        knee = tibia.bone.head_local.copy()
        ankle = tarsus.bone.head_local.copy()
        axis = (ankle - start).normalized()
        bend = knee - start - axis * (knee - start).dot(axis)
        if bend.length < 1e-5:
            bend = Vector((1, 0, 0)).cross(axis)
        legs.append((side, index, femur, tibia, tarsus, ankle, bend.normalized()))

def matrix_at(original, head, old_direction, new_direction):
    q = old_direction.rotation_difference(new_direction)
    out = q.to_matrix().to_4x4() @ original.to_3x3().to_4x4()
    out.translation = head
    return out

def foot_path(phase):
    # The planted foot travels backwards in the creature's coordinates at
    # exactly the same speed as the harness translates the body forwards.
    travel = speed * (N * stance) / 24.0
    if phase < stance:
        return (-travel / 2 + travel * phase / stance, 0.0)
    t = (phase - stance) / (1.0 - stance)
    # Hermite return: continuous velocity at both ground contacts.
    m = speed * (N * (1.0 - stance)) / 24.0
    h00 = 2*t**3 - 3*t**2 + 1
    h10 = t**3 - 2*t**2 + t
    h01 = -2*t**3 + 3*t**2
    h11 = t**3 - t**2
    y = h00 * (travel / 2) + h10 * m + h01 * (-travel / 2) + h11 * m
    return y, 0.115 * math.sin(math.pi*t)**2

for frame in range(1, N + 2):
    # Explicitly repeat frame one at the end, including all secondary motion.
    cycle = ((frame - 1) % N) / N
    for pb in bones:
        pb.matrix_basis = Matrix.Identity(4)
    thorax = bones['thorax']
    # Two gentle rises per cycle, timed with tripod exchange.
    dz = -0.04 + 0.006 * math.cos(4 * math.pi * (cycle + 0.10))
    thorax.location = thorax.bone.matrix_local.to_3x3().inverted() @ Vector((0, 0, dz))
    bpy.context.view_layer.update()

    for side, index, femur, tibia, tarsus, rest_ankle, bend_ref in legs:
        offset = 0.0 if ((side == 'L') == (index != 1)) else 0.5
        phase = (cycle + offset + 0.10) % 1.0
        y, z = foot_path(phase)
        target = rest_ankle + Vector((0, y, z))
        # Solve the two long leg segments geometrically, retaining the rig's
        # original knee-bend direction, then keep the ankle's orientation.
        fm = femur.matrix.copy()
        tm = tibia.matrix.copy()
        am = tarsus.matrix.copy()
        hip = fm.translation.copy()
        knee0 = tm.translation.copy()
        ankle0 = am.translation.copy()
        a = (knee0 - hip).length
        b = (ankle0 - knee0).length
        v = target - hip
        distance = max(1e-6, min(v.length, a + b - 1e-6))
        direction = v.normalized()
        bend = bend_ref - direction * bend_ref.dot(direction)
        if bend.length < 1e-6:
            bend = direction.cross(Vector((1, 0, 0)))
        bend.normalize()
        along = (a*a - b*b + distance*distance) / (2*distance)
        height = math.sqrt(max(0.0, a*a - along*along))
        knee = hip + direction * along + bend * height
        ankle = hip + direction * distance
        femur.matrix = matrix_at(fm, hip, knee0 - hip, knee - hip)
        bpy.context.view_layer.update()
        tibia.matrix = matrix_at(tm, knee, ankle0 - knee0, ankle - knee)
        bpy.context.view_layer.update()
        am.translation = ankle
        tarsus.matrix = am
        bpy.context.view_layer.update()
        for pb in (femur, tibia, tarsus):
            pb.keyframe_insert(data_path='rotation_quaternion', frame=frame, group=pb.name)
            pb.keyframe_insert(data_path='location', frame=frame, group=pb.name)
    thorax.keyframe_insert(data_path='location', frame=frame, group=thorax.name)

# Linear per-frame interpolation preserves the precisely planted foot samples.
for fc in action.fcurves:
    for kp in fc.keyframe_points:
        kp.interpolation = 'LINEAR'
scene.frame_set(1)
