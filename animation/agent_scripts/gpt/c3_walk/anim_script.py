import bpy, math
from mathutils import Vector, Matrix
from math import sin, cos, pi, sqrt

scene = bpy.context.scene
scene.render.fps = 24
rig = bpy.data.objects['rig']
bpy.context.view_layer.objects.active = rig
rig.animation_data_clear()
action = bpy.data.actions.new('walk')
rig.animation_data_create()
rig.animation_data.action = action
N = 40
stance = .75
speed = .28
stroke = speed * (N / 24) * stance
action['speed_mps'] = speed
action.use_frame_range = True
action.frame_start, action.frame_end = 1, N + 1
scene.frame_start, scene.frame_end = 1, N + 1
legs = [('hind','L',0), ('fore','L',.25), ('hind','R',.5), ('fore','R',.75)]

# Assign a pose-bone world-space orientation while preserving its actual head.
def orient(pb, q):
    head = pb.head.copy()
    pb.matrix = Matrix.Translation(head) @ q.to_matrix().to_4x4()
    bpy.context.view_layer.update()

def align(pb, direction):
    b = pb.bone
    rest_direction = (b.tail_local - b.head_local).normalized()
    rest_q = b.matrix_local.to_quaternion()
    orient(pb, rest_direction.rotation_difference(direction.normalized()) @ rest_q)

previous = {}
for frame in range(1, N+2):
    t = ((frame-1) % N) / N
    # Start each frame from the same unposed rig.
    scene.frame_set(frame)
    for pb in rig.pose.bones:
        pb.rotation_mode = 'QUATERNION'
        pb.rotation_quaternion = (1,0,0,0)
        pb.location = (0,0,0)
    root = rig.pose.bones['pelvis']
    root.location = root.bone.matrix_local.to_3x3().inverted() @ Vector((0,0,-.085 + .004*cos(4*pi*t)))
    for side, sign in [('L',1),('R',-1)]:
        for name, amp in [('arm_upper',.25),('arm_lower',.065)]:
            rig.pose.bones[f'{name}.{side}'].rotation_quaternion = __import__('mathutils').Quaternion((1,0,0), sign*amp*sin(2*pi*t+pi/4))
    for name, amp, phase in [('torso1',.025,0),('torso2',.018,.4),('neck1',.02,1),('tail1',.06,.4),('tail2',.07,0),('tail3',.06,-.4)]:
        rig.pose.bones[name].rotation_quaternion = __import__('mathutils').Quaternion((0,1,0),amp*sin(2*pi*t+phase))
    bpy.context.view_layer.update()
    for typ, side, offset in legs:
        u = (t-offset) % 1.0
        if u < stance:
            dy = -stroke/2 + stroke*u/stance
            dz = 0
        else:
            s = (u-stance)/(1-stance)
            # Hermite curve matches the planted-foot speed at both ends.
            m = speed*(N/24)*(1-stance)
            dy = (2*s**3-3*s*s+1)*(stroke/2) + (s**3-2*s*s+s)*m + (-2*s**3+3*s*s)*(-stroke/2) + (s**3-s*s)*m
            dz = .09*sin(pi*s)**2
        upper = rig.pose.bones[('hind_thigh' if typ=='hind' else 'fore_upper')+'.'+side]
        lower = rig.pose.bones[('hind_shin' if typ=='hind' else 'fore_lower')+'.'+side]
        cannon = rig.pose.bones[f'{typ}_cannon.{side}']
        hoof = rig.pose.bones[f'{typ}_hoof.{side}']
        toe = rig.pose.bones[f'{typ}_toe.{side}']
        p = upper.head.copy()
        target = cannon.bone.head_local + Vector((0, dy - (.10 if typ == 'hind' and side == 'L' else 0), dz))
        v = target-p
        d = v.length
        a,b = upper.bone.length, lower.bone.length
        d = min(max(d, abs(a-b)+1e-5), a+b-1e-5)
        axis = v.normalized()
        along = (a*a-b*b+d*d)/(2*d)
        height = sqrt(max(0,a*a-along*along))
        bend = Vector((0, 1 if typ=='hind' else -1, 0))
        bend = (bend - axis*bend.dot(axis)).normalized()
        knee = p + axis*along + bend*height
        align(upper, knee-p)
        align(lower, target-knee)
        orient(cannon, cannon.bone.matrix_local.to_quaternion())
        orient(hoof, hoof.bone.matrix_local.to_quaternion())
        orient(toe, toe.bone.matrix_local.to_quaternion())
    for pb in rig.pose.bones:
        q = pb.rotation_quaternion.copy()
        if pb.name in previous and q.dot(previous[pb.name]) < 0:
            pb.rotation_quaternion = -q
        previous[pb.name] = pb.rotation_quaternion.copy()
        pb.keyframe_insert(data_path='rotation_quaternion',frame=frame,group=pb.name)
        if pb.name == 'pelvis':
            pb.keyframe_insert(data_path='location',frame=frame,group=pb.name)
for fc in action.fcurves:
    for key in fc.keyframe_points:
        key.interpolation = 'LINEAR'
scene.frame_set(1)
