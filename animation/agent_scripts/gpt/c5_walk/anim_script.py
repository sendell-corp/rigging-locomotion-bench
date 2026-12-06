import bpy
import math
from mathutils import Vector, Matrix

rig = bpy.data.objects['rig']
scene = bpy.context.scene
scene.render.fps = 24
scene.render.fps_base = 1.0
if rig.animation_data:
    rig.animation_data_clear()
for act in list(bpy.data.actions):
    bpy.data.actions.remove(act)
action = bpy.data.actions.new('walk')
rig.animation_data_create()
rig.animation_data.action = action
action.use_frame_range = True
N = 40
action.frame_start = 1
action.frame_end = N + 1
speed = 0.30
action['speed_mps'] = speed

for p in rig.pose.bones:
    p.rotation_mode = 'QUATERNION'
    p.matrix_basis = Matrix.Identity(4)
bpy.context.view_layer.update()
rest = {b.name: b.matrix_local.copy() for b in rig.data.bones}
heads = {b.name: b.head_local.copy() for b in rig.data.bones}
tails = {b.name: b.tail_local.copy() for b in rig.data.bones}

# The animal walks in four evenly spaced beats. Each planted hand or foot
# moves back relative to the travelling body at exactly the declared speed.
duty = 0.75
stride = speed * N / 24.0

def trajectory(t, offset):
    p = (t - offset) % 1.0
    if p < duty:
        return stride * (p - duty / 2), 0.0
    u = (p - duty) / (1.0 - duty)
    # Match the planted velocity at either end of the return swing.
    reach = stride*duty/2
    tangent = stride*(1-duty)
    u2, u3 = u*u, u*u*u
    y = (2*u3-3*u2+1)*reach + (u3-2*u2+u)*tangent
    y += (-2*u3+3*u2)*(-reach) + (u3-u2)*tangent
    return y, 0.105 * math.sin(math.pi*u)**1.5

def orient(name, start, end):
    # Rotate the rest bone onto the desired segment, retaining its roll.
    d0 = (tails[name] - heads[name]).normalized()
    d1 = (end - start).normalized()
    q = d0.rotation_difference(d1)
    m = q.to_matrix().to_4x4() @ rest[name]
    m.translation = start
    rig.pose.bones[name].matrix = m
    bpy.context.view_layer.update()

def move_bone(name, position):
    m = rest[name].copy()
    m.translation = position
    rig.pose.bones[name].matrix = m
    bpy.context.view_layer.update()

def chain(a, b, end, offset, lift):
    start = rig.pose.bones[a].head.copy()
    goal = heads[end] + Vector((0, offset, lift + (0.0012 if end.startswith("hand") else 0.0)))
    l1 = rig.data.bones[a].length
    l2 = rig.data.bones[b].length
    v = goal - start
    d = min(max(v.length, abs(l1-l2)+0.00001), l1+l2-0.00001)
    axis = v.normalized()
    rest_axis = (heads[end] - heads[a]).normalized()
    bend = heads[b] - heads[a]
    bend -= rest_axis * bend.dot(rest_axis)
    if bend.length < 0.001:
        bend = Vector((0, 1, 0))
    bend -= axis * bend.dot(axis)
    bend.normalize()
    along = (l1*l1 - l2*l2 + d*d)/(2*d)
    height = math.sqrt(max(0, l1*l1-along*along))
    joint = start + axis*along + bend*height
    actual_goal = start + axis*d
    orient(a, start, joint)
    orient(b, joint, actual_goal)
    move_bone(end, actual_goal)
    # Preserve the ground-facing orientation of toe/fingers as well.
    child = 'toe' if end.startswith('foot') else 'fingers'
    suffix = end[-2:]
    cname = child + suffix
    move_bone(cname, actual_goal + (heads[cname] - heads[end]))

for frame in range(1, N+2):
    scene.frame_set(frame)
    t = ((frame-1) % N) / N
    # A low, heavy torso makes room for the bent supporting limbs.
    root = rig.pose.bones['root']
    root.location = rig.data.bones['root'].matrix_local.to_3x3().inverted() @ Vector((-0.04*math.cos(2*math.pi*t), 0, -0.105 + 0.012*math.cos(4*math.pi*t)))
    bpy.context.view_layer.update()
    # Lateral sequence: left hind, left hand, right hind, right hand.
    for a,b,end,phase in [('thigh.L','shin.L','foot.L',0.00),
                          ('upper_arm.L','forearm.L','hand.L',0.25),
                          ('thigh.R','shin.R','foot.R',0.50),
                          ('upper_arm.R','forearm.R','hand.R',0.75)]:
        y,z = trajectory(t, phase)
        chain(a,b,end,y,z)
    for name in ['root','thigh.L','shin.L','foot.L','toe.L','thigh.R','shin.R','foot.R','toe.R',
                 'upper_arm.L','forearm.L','hand.L','fingers.L','upper_arm.R','forearm.R','hand.R','fingers.R']:
        p=rig.pose.bones[name]
        p.keyframe_insert(data_path='location', frame=frame, group=name)
        p.keyframe_insert(data_path='rotation_quaternion', frame=frame, group=name)
for fc in action.fcurves:
    for k in fc.keyframe_points:
        k.interpolation = 'LINEAR'
scene.frame_start = 1
scene.frame_end = N
scene.frame_set(1)
