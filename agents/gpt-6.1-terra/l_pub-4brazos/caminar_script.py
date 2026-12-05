"""Marcha procedural a 30 fps. Ejecutar: ../herramientas/bpy.sh caminar_script.py

El avance se construye en distancias sobre el camino. Cada pie conserva su
posición mundial durante el apoyo; entre apoyos se resuelve la rodilla por
cinemática inversa y se eleva el pie por encima del terreno muestreado.
"""
import bpy, math, os, sys
from mathutils import Vector, Matrix, Quaternion
sys.path.insert(0, os.path.abspath('../herramientas'))
import suelo
def _update():
    # Las matrices de los descendientes se evalúan de forma diferida en Blender.
    bpy.context.view_layer.update()


def _point_bone(pose_bone, current_vector, desired_vector):
    """Alinea el vector hacia el siguiente hueso sin desplazar su cabeza."""
    if current_vector.length_squared < 1e-16 or desired_vector.length_squared < 1e-16:
        return
    delta = current_vector.rotation_difference(desired_vector).to_matrix().to_4x4()
    head = pose_bone.matrix.translation.copy()
    pose_bone.matrix = (Matrix.Translation(head) @ delta @
                        Matrix.Translation(-head) @ pose_bone.matrix)
    _update()


def solve(arm, side, ankle_world, foot_rotation_world):
    """Posa una pierna y devuelve el tobillo alcanzado en el espacio mundial.

    `side` es 'l' o 'r'; `ankle_world` es la posición deseada de la cabeza de
    foot; `foot_rotation_world` es el cuaternión absoluto de ese hueso en el
    mundo (o una matriz de rotación). La pelvis debe estar ya posada. El
    objetivo se recorta si está fuera del alcance de los dos segmentos.
    """
    thigh = arm.pose.bones['thigh_' + side]
    calf = arm.pose.bones['calf_' + side]
    foot = arm.pose.bones['foot_' + side]
    pelvis = arm.pose.bones['pelvis']

    # Empezar desde la pose de reposo relativa al padre evita que el giro axial
    # de la pierna dependa de la pose que se calculó en el cuadro anterior.
    for bone in (thigh, calf, foot):
        bone.rotation_mode = 'QUATERNION'
        bone.rotation_quaternion = Quaternion((1, 0, 0, 0))
        bone.location = (0, 0, 0)
        bone.scale = (1, 1, 1)
    _update()

    hip = thigh.head.copy()
    knee_rest = calf.head.copy()
    ankle_rest = foot.head.copy()
    upper = (knee_rest - hip).length
    lower = (ankle_rest - knee_rest).length
    if upper < 1e-8 or lower < 1e-8:
        raise ValueError('La pierna tiene un segmento de longitud cero')

    target = arm.matrix_world.inverted() @ Vector(ankle_world)
    offset = target - hip
    distance = offset.length
    if distance < 1e-8:
        direction = (ankle_rest - hip).normalized()
    else:
        direction = offset / distance
    # Mantener un pequeño ángulo en la rodilla evita la singularidad y el
    # parpadeo al pasar por la extensión completa.
    distance = max(abs(upper - lower) + 1e-5,
                   min(distance, upper + lower - 1e-5))
    target = hip + direction * distance

    # Transportar la dirección delantera de reposo con el movimiento de la
    # pelvis; proyectarla en el plano perpendicular al eje cadera-tobillo.
    arm_rotation = arm.matrix_world.to_quaternion()
    rest_forward = arm_rotation.inverted() @ Vector((0, -1, 0))
    pelvis_delta = (pelvis.matrix.to_quaternion() @
                    pelvis.bone.matrix_local.to_quaternion().inverted())
    forward = pelvis_delta @ rest_forward
    pole = forward - direction * forward.dot(direction)
    if pole.length_squared < 1e-10:
        # Caso degenerado: buscar otro vector no paralelo a la pierna.
        pole = Vector((1, 0, 0)).cross(direction)
        if pole.length_squared < 1e-10:
            pole = Vector((0, 1, 0)).cross(direction)
    pole.normalize()
    along = (upper * upper - lower * lower + distance * distance) / (2 * distance)
    height = math.sqrt(max(0.0, upper * upper - along * along))
    knee = hip + direction * along + pole * height

    _point_bone(thigh, knee_rest - hip, knee - hip)
    _point_bone(calf, foot.head - calf.head, target - calf.head)

    if hasattr(foot_rotation_world, 'to_quaternion'):
        rotation = foot_rotation_world.to_quaternion()
    else:
        rotation = Quaternion(foot_rotation_world)
    rotation.normalize()
    local_rotation = arm_rotation.inverted() @ rotation
    foot.matrix = Matrix.LocRotScale(foot.head.copy(), local_rotation, Vector((1, 1, 1)))
    _update()
    return arm.matrix_world @ foot.head


FPS = 30
DT = 15                         # cuadros entre apoyos alternos

def clamp(x, a, b): return max(a, min(b, x))
def smooth(x):
    x = clamp(x, 0., 1.)
    return x*x*(3.-2.*x)

def path(route, s):
    if route != 'giro': return Vector((0., -s, 0.)), 0.
    if s <= 4: return Vector((0., -s, 0.)), 0.
    a = min(s-4, math.pi/2)
    if s <= 4+math.pi/2:
        return Vector((-1+math.cos(a), -4-math.sin(a), 0.)), -a
    return Vector((-1-(s-4-math.pi/2), -5., 0.)), -math.pi/2

def height(route, p): return float(suelo.altura(route, p.x, -p.y))

def anchors(route, length):
    # Se reserva espacio para la deformación de la punta y el talón en cada huella.
    if route == 'escalera':
        a = [0.25, .55, .85, 1.15, 1.45, 1.75]
        a += [2.025 + .30*i for i in range(6)]
        a += [3.957, 4.257, 4.557]
        a += [4.890 + .30*i for i in range(6)]
        a += [6.690, 6.957, 7.257, 7.557, 7.857, 8.157, 8.457, 8.757, 9.057, 9.357, 9.657, 9.957, 10.02]
    else:
        a = []
        p = .30
        while p < length-.12:
            a.append(p); p += .30
        a.extend([length-.03, length+.03])
    return a

def foot_point(route, dist, side):
    p, yaw = path(route, dist)
    # Offset lateral en el sistema del personaje.
    p += Matrix.Rotation(yaw, 4, 'Z') @ Vector((side*.0876, 0., 0.))
    p.z = height(route, p) + .1016
    if route == 'irregular':
        forward = Matrix.Rotation(yaw, 4, 'Z') @ Vector((0., -1., 0.))
        slope = math.tan(ground_pitch(route, p, yaw))
        p.z = .1016 + max(height(route, p + forward*d) - slope*d for d in (-.06, -.03, 0., .03, .06, .09, .12, .15, .18, .21, .235))
    return p, yaw

def ground_pitch(route, p, yaw):
    if route == 'escalera': return 0.
    forward = Matrix.Rotation(yaw, 4, 'Z') @ Vector((0., -1., 0.))
    a = height(route, p-forward*.045); b = height(route, p+forward*.13)
    return clamp(math.atan2(b-a, .175), -.20, .20)

def bone_world_rotation(pb, axis, angle):
    # Eje expresado en el sistema de reposo del armature (relativo al padre).
    q = pb.bone.matrix_local.to_quaternion()
    pb.rotation_mode = 'QUATERNION'
    pb.rotation_quaternion = q.inverted() @ Quaternion(Vector(axis), angle) @ q

def key_rot(pb, f): pb.keyframe_insert(data_path='rotation_quaternion', frame=f, group=pb.name)

def main():
    bpy.ops.object.select_all(action='SELECT'); bpy.ops.object.delete(use_global=False)
    bpy.ops.import_scene.gltf(filepath=os.path.abspath('rig_ref.glb'))
    arm = next(o for o in bpy.context.scene.objects if o.type == 'ARMATURE')
    scene = bpy.context.scene; scene.render.fps = FPS; scene.render.fps_base = 1
    for route in ('recto', 'giro', 'rampa', 'escalera', 'irregular'):
        if arm.animation_data: arm.animation_data_clear()
        for action in list(bpy.data.actions): bpy.data.actions.remove(action)
        for pb in arm.pose.bones:
            pb.rotation_mode = 'QUATERNION'; pb.rotation_quaternion = (1,0,0,0); pb.location = (0,0,0); pb.scale = (1,1,1)
        length = 4+math.pi/2+4 if route == 'giro' else 10.
        places = anchors(route, length)
        # Uno de los dos pies se mueve en cada paso; el otro permanece plantado.
        contacts = [foot_point(route, -.0556, 1), foot_point(route, -.0556, -1)]
        steps = []
        for i, dist in enumerate(places):
            side = i % 2
            new = foot_point(route, dist, 1 if side == 0 else -1)
            old = contacts[side]
            other = contacts[1-side]
            steps.append((side, old, new, other))
            contacts[side] = new
        # En el tramo final ambos pies quedan apoyados antes de detenerse.
        total = len(steps)*DT
        scene.frame_start = 1; scene.frame_end = total+1
        pelvis = arm.pose.bones['pelvis']; rest = pelvis.bone.matrix_local.copy()
        rest_head = pelvis.bone.head_local.copy()
        for frame in range(1, total+2):
            scene.frame_set(frame)
            t = (frame-1)/DT
            i = min(int(t), len(steps)-1); u = 1. if frame == total+1 else t-i
            side, old, new, other = steps[i]
            v = smooth((u-.25)/.50) if route == 'escalera' else smooth((u-.08)/.84)
            swing = old[0].lerp(new[0], v)
            # Elevación adicional al subir/bajar para rebasar el borde del peldaño.
            z0, z1 = old[0].z, new[0].z
            if route == 'escalera':
                # Primero despegar verticalmente, después avanzar por encima
                # de la arista y solo entonces bajar sobre la siguiente huella.
                lift = smooth((u-.08)/.17)
                lower = smooth((u-.75)/.17)
                clearance = max(z0, z1) + .045
                swing.z = z0 + (clearance-z0)*lift + (z1-clearance)*lower
            elif 0 < v < 1:
                swing.z = z0*(1-v)+z1*v + .07*math.sin(math.pi*v)
                for q in (0., .5, 1.):
                    probe = swing.copy(); probe.y += (q-.5)*.16
                    swing.z = max(swing.z, height(route, probe)+.1016 + .025*math.sin(math.pi*v))
            syaw = old[1]*(1-v)+new[1]*v
            feet = [None, None]; feet[side] = (swing, syaw); feet[1-side] = other
            # El cuerpo sigue el centro de los dos puntos de apoyo y se inclina
            # suavemente hacia el pie que soporta la carga.
            p0, p1 = feet[0][0], feet[1][0]
            center = (p0+p1)*.5
            progress = ((places[i-1] if i else -.0556) + (places[i] - (places[i-1] if i else -.0556))*smooth(u))
            progress = clamp(progress-.10, 0., length)
            centerline, yaw = path(route, progress)
            # Mantener el centro cerca del pie de apoyo durante el balanceo.
            lateral = .020*math.sin(math.pi*u) * (1 if side == 1 else -1)
            centerline += Matrix.Rotation(yaw, 4, 'Z') @ Vector((lateral, 0., 0.))
            floorz = (p0.z + p1.z)*.5 - .1016
            floorz -= max(0., swing.z - (z0*(1-v)+z1*v))*.5
            bob = .012*math.cos(2*math.pi*u)
            # Rebajar el tronco para conservar flexión de rodilla y alcance.
            target = Vector((centerline.x, centerline.y, rest_head.z + floorz - .095 + bob))
            R = Matrix.Rotation(yaw, 4, 'Z')
            pelvis.matrix = Matrix.Translation(target) @ R @ Matrix.Translation(-rest_head) @ rest
            bpy.context.view_layer.update()
            pelvis.keyframe_insert(data_path='location', frame=frame, group='pelvis')
            key_rot(pelvis, frame)
            for j, suffix in enumerate(('l','r')):
                fp, fyaw = feet[j]
                pitch = ground_pitch(route, fp, fyaw)
                # Rotación global del pie relativa a su orientación de reposo.
                foot_rot = (Matrix.Rotation(fyaw, 4, 'Z') @ Matrix.Rotation(-pitch, 4, 'X') @ arm.pose.bones['foot_'+suffix].bone.matrix_local).to_quaternion()
                solve(arm, suffix, fp, foot_rot)
                for nm in ('thigh_', 'calf_', 'foot_'):
                    key_rot(arm.pose.bones[nm+suffix], frame)
            # Los cuatro brazos caen y contrabalancean en pares, con codos flexionados.
            phase = math.sin(math.pi*(i+u))
            for suffix, s in (('l', 1), ('r', -1)):
                for ext, factor in (('', 1.), ('.b', -.72)):
                    upper = arm.pose.bones['upperarm_'+suffix+ext]
                    lower = arm.pose.bones['lowerarm_'+suffix+ext]
                    q = upper.bone.matrix_local.to_quaternion()
                    worldq = Quaternion((1,0,0), .17*phase*s*factor) @ Quaternion((0,1,0), 1.10*s)
                    upper.rotation_quaternion = q.inverted() @ worldq @ q
                    bone_world_rotation(lower, (0,1,0), -.22*s)
                    key_rot(upper, frame); key_rot(lower, frame)
        action = arm.animation_data.action
        action.name = 'Caminar_'+route
        for fc in action.fcurves:
            for k in fc.keyframe_points: k.interpolation = 'LINEAR'
        bpy.ops.export_scene.gltf(filepath=os.path.abspath('caminar_'+route+'.glb'), export_format='GLB',
            export_animations=True, export_animation_mode='ACTIONS', export_frame_range=True,
            export_force_sampling=True, export_yup=True)
        print('GUARDADO', route, 'cuadros', scene.frame_end, flush=True)

if __name__ == '__main__': main()
