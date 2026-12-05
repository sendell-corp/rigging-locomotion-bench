import bpy, math, sys, os
from mathutils import Vector, Matrix, Quaternion
sys.path.insert(0, os.path.abspath('../herramientas'))
import suelo

# Coordenadas de trabajo de Blender: Z arriba, avance inicial hacia -Y.
FPS = 30
SPEED = 0.85
STRIDE = 0.90
DUTY = 0.75
NAMES = ('recto', 'giro', 'rampa', 'escalera', 'irregular')
LEGS = (('Back', 'L', 0.00), ('Front', 'L', 0.75),
        ('Back', 'R', 0.50), ('Front', 'R', 0.25))

def path(s, turn):
    if not turn or s <= 4:
        return Vector((0, -s, 0)), 0.0
    if s < 4 + math.pi / 2:
        a = s - 4
        return Vector((-1 + math.cos(a), -4 - math.sin(a), 0)), -a
    return Vector((-1 - (s - 4 - math.pi / 2), -5, 0)), -math.pi / 2

def ground(name, p):
    return float(suelo.altura(name, p.x, -p.y))

def smooth(t):
    t = max(0., min(1., t))
    return t*t*(3-2*t)

def place_foot(s, lateral, forward, turn):
    p, a = path(s + forward, turn)
    p += Matrix.Rotation(a, 4, 'Z') @ Vector((lateral, 0, 0))
    return p

def orient_bone(pb, head, direction, yaw_quat):
    rest = pb.bone.matrix_local.to_quaternion()
    initial_dir = yaw_quat @ (rest @ Vector((0, 1, 0)))
    q = initial_dir.rotation_difference(direction.normalized()) @ yaw_quat @ rest
    pb.matrix = Matrix.Translation(head) @ q.to_matrix().to_4x4()

def build(name):
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.object.delete(use_global=False)
    for old_action in list(bpy.data.actions):
        bpy.data.actions.remove(old_action)
    bpy.ops.import_scene.gltf(filepath=os.path.abspath('rig_ref.glb'))
    arm = next(o for o in bpy.context.scene.objects if o.type == 'ARMATURE')
    bpy.context.view_layer.objects.active = arm
    for pb in arm.pose.bones:
        pb.rotation_mode = 'QUATERNION'
    if arm.animation_data:
        arm.animation_data_clear()
    action = bpy.data.actions.new('Caminar_' + name)
    arm.animation_data_create()
    arm.animation_data.action = action
    body = arm.pose.bones['Body']
    rest_body = body.bone.matrix_local.copy()
    turn = name == 'giro'
    distance = 4 + math.pi/2 + 4 if turn else 10.0
    last = math.ceil(distance / SPEED * FPS)
    scene = bpy.context.scene
    scene.render.fps = FPS
    scene.frame_start, scene.frame_end = 1, last + 1
    # The first and last half second ease into and out of the walk.
    duration = last / FPS
    ease_time = 0.45
    def travelled(t):
        # Integrate a linear speed ramp; normalize to end exactly at the goal.
        if t < ease_time:
            d = t*t/(2*ease_time)
        elif t > duration-ease_time:
            rem = duration-t
            d = duration-ease_time-rem*rem/(2*ease_time)
        else:
            d = t-ease_time/2
        return distance * d/(duration-ease_time)
    for frame in range(1, last+2):
        t = (frame-1)/FPS
        s = travelled(t)
        center, yaw = path(s, turn)
        qyaw = Quaternion((0,0,1), yaw)
        # Look under the shoulders and hips so the torso follows the slope.
        pf = place_foot(s, 0, .34, turn)
        pbk = place_foot(s, 0, -.70, turn)
        hf, hb = ground(name, pf), ground(name, pbk)
        pitch = -max(-0.43, min(0.43, math.atan2(hf-hb, 1.04)))
        qbody = qyaw @ Quaternion((1,0,0), pitch)
        # Lower the body slightly to retain knee flexion and give the legs reach.
        elevation = .5*(hf+hb) - .095 + .012*math.cos(4*math.pi*s/STRIDE)
        body_head = rest_body.translation + center + Vector((0,0,elevation))
        body.matrix = Matrix.Translation(body_head) @ qbody.to_matrix().to_4x4() @ rest_body.to_quaternion().to_matrix().to_4x4()
        bpy.context.view_layer.update()
        body.keyframe_insert(data_path='location', frame=frame, group='Body')
        body.keyframe_insert(data_path='rotation_quaternion', frame=frame, group='Body')
        for region, side, phase_offset in LEGS:
            upper = arm.pose.bones[region+'UpLeg.'+side]
            lower = arm.pose.bones[region+'LowLeg.'+side]
            foot = arm.pose.bones[region+'Foot.'+side]
            restfoot = foot.bone.head_local
            lateral = restfoot.x
            forward = -restfoot.y
            phase = (s/STRIDE + phase_offset) % 1.0
            land_s = s - phase*STRIDE
            a = place_foot(land_s, lateral, forward + DUTY*STRIDE/2, turn)
            a.z = ground(name, a) + .019
            if phase < DUTY:
                target = a
            else:
                u = (phase-DUTY)/(1-DUTY)
                b = place_foot(land_s+STRIDE, lateral, forward+DUTY*STRIDE/2, turn)
                b.z = ground(name, b) + .019
                v = smooth(u)
                target = a.lerp(b, v)
                lift = .105 if name != 'escalera' else .20
                target.z += lift*math.sin(math.pi*u)
                target.z = max(target.z, ground(name, target) + .019)
            # Two-segment analytical IK. Knee direction retains the rig's bend.
            shoulder = upper.matrix.translation.copy()
            delta = target - shoulder
            dist = max(.0001, delta.length)
            l1, l2 = upper.bone.length, lower.bone.length
            d = min(dist, l1+l2-.0001)
            axis = delta.normalized()
            pole = qyaw @ Vector((0, -1 if region == 'Front' else 1, 0))
            pole -= axis * pole.dot(axis)
            if pole.length < .0001:
                pole = Vector((0,1,0))
            pole.normalize()
            along = (l1*l1 - l2*l2 + d*d)/(2*d)
            height = math.sqrt(max(0, l1*l1 - along*along))
            knee = shoulder + along*axis + height*pole
            orient_bone(upper, shoulder, knee-shoulder, qyaw)
            bpy.context.view_layer.update()
            actual_knee = lower.matrix.translation.copy()
            orient_bone(lower, actual_knee, target-actual_knee, qyaw)
            bpy.context.view_layer.update()
            # The hoof remains level while the joints above it move.
            foot_head = foot.matrix.translation.copy()
            foot.matrix = Matrix.Translation(foot_head) @ (qyaw @ foot.bone.matrix_local.to_quaternion()).to_matrix().to_4x4()
            for bone in (upper, lower, foot):
                bone.keyframe_insert(data_path='rotation_quaternion', frame=frame, group=bone.name)
        # Restrained counter-motion gives head and tail a little life.
        for bone_name, amplitude, lag in (('Neck', .022, 0), ('Head', -.018, .2), ('Tail1', .035, .8), ('Tail2', .025, 1.3)):
            p = arm.pose.bones[bone_name]
            p.rotation_quaternion = Quaternion((1,0,0) if bone_name in ('Neck','Head') else (0,0,1), amplitude*math.sin(2*math.pi*s/STRIDE+lag))
            p.keyframe_insert(data_path='rotation_quaternion', frame=frame, group=bone_name)
    for fc in action.fcurves:
        for key in fc.keyframe_points:
            key.interpolation = 'LINEAR'
    scene.frame_set(1)
    bpy.ops.export_scene.gltf(filepath=os.path.abspath('caminar_'+name+'.glb'), export_format='GLB', export_animations=True, export_animation_mode='ACTIONS', export_frame_range=True, export_yup=True)

for name in NAMES:
    build(name)
