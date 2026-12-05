import bpy, math, sys, os
from mathutils import Vector, Matrix

# Ground uses glTF X,Z; Blender represents forward as -Y and up as +Z.
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.abspath('../herramientas'))
import suelo

bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete(use_global=False)
bpy.ops.import_scene.gltf(filepath=os.path.abspath('rig_ref.glb'))
scene = bpy.context.scene
scene.render.fps = 30
arm = next(o for o in scene.objects if o.type == 'ARMATURE')
bpy.context.view_layer.objects.active = arm
bones = arm.data.bones
pose = arm.pose.bones
for p in pose:
    p.rotation_mode = 'QUATERNION'

# All calculations are in armature coordinates. The imported rig normally has an
# identity object transform; converting explicitly also handles a transformed rig.
W = arm.matrix_world.copy()
Wi = W.inverted()
rest = {b.name: b.matrix_local.copy() for b in bones}

def Vworld(p):
    return Wi @ Vector(p)

def rest_world(name):
    return W @ bones[name].head_local

# Sole height and front/back extents measured from vertices influenced by each foot.
foot_info = {}
for side in ('l', 'r'):
    ids = {'foot_'+side, 'ball_'+side}
    pts = []
    for obj in bpy.context.scene.objects:
        if obj.type != 'MESH':
            continue
        indices = {g.index for g in obj.vertex_groups if g.name in ids}
        for vert in obj.data.vertices:
            if sum(g.weight for g in vert.groups if g.group in indices) > 0.65:
                pts.append(obj.matrix_world @ vert.co)
    ankle = rest_world('foot_'+side)
    if not pts:
        raise RuntimeError('No foot vertices for '+side)
    sole = min(p.z for p in pts)
    low = [p for p in pts if p.z < sole + 0.035]
    foot_info[side] = {'height': ankle.z-sole,
                       'front': max(-p.y+ankle.y for p in low),
                       'back': max(p.y-ankle.y for p in low),
                       'lateral': ankle.x, 'fore': -ankle.y}
    print('foot', side, foot_info[side], flush=True)

# Align the rest direction to a desired direction while keeping its natural twist.
def aim(name, head, direction, yaw):
    b = bones[name]
    R = Matrix.Rotation(yaw, 4, 'Z')
    # Desired direction and head are world-space; convert to the rig's coordinates.
    basis = Wi.to_3x3() @ R.to_3x3() @ W.to_3x3()
    rest_dir = basis @ (b.tail_local-b.head_local)
    target = Wi.to_3x3() @ direction
    q = rest_dir.rotation_difference(target)
    M = (q.to_matrix() @ basis @ rest[name].to_3x3()).to_4x4()
    M.translation = Vworld(head)
    pose[name].matrix = M
    bpy.context.view_layer.update()


def two_bone(side, ankle, yaw):
    upper, lower, foot = 'thigh_'+side, 'calf_'+side, 'foot_'+side
    H = W @ pose[upper].head
    A = Vector(ankle)
    a = (rest_world(lower)-rest_world(upper)).length
    b = (rest_world(foot)-rest_world(lower)).length
    delta = A-H
    dist = max(0.00001, min(delta.length, a+b-0.0001))
    axis = delta.normalized()
    along = (a*a - b*b + dist*dist) / (2*dist)
    bend = math.sqrt(max(0, a*a-along*along))
    forward = Matrix.Rotation(yaw, 4, 'Z').to_3x3() @ Vector((0,-1,0))
    forward = (forward - axis*forward.dot(axis)).normalized()
    K = H + axis*along + forward*bend
    aim(upper, H, K-H, yaw)
    aim(lower, K, A-K, yaw)
    return H, K


def set_foot(side, ankle, yaw, pitch):
    name = 'foot_'+side
    R = Matrix.Rotation(yaw, 4, 'Z') @ Matrix.Rotation(pitch, 4, 'X')
    # Rest foot orientation is preserved, with a small terrain-following pitch.
    worldrot = R.to_3x3() @ W.to_3x3() @ rest[name].to_3x3()
    M = (Wi.to_3x3() @ worldrot).to_4x4()
    M.translation = Vworld(ankle)
    pose[name].matrix = M
    bpy.context.view_layer.update()


def arms(yaw, phase, strength):
    R = Matrix.Rotation(yaw, 4, 'Z').to_3x3()
    for side, sign in (('l',1), ('r',-1)):
        swing = sign*0.27*math.sin(phase)*strength
        name = 'upperarm_'+side
        H = W @ pose[name].head
        direction = R @ Vector((sign*0.12, swing, -1.0))
        aim(name, H, direction, yaw)
        name = 'lowerarm_'+side
        H = W @ pose[name].head
        direction = R @ Vector((sign*0.08, swing-0.16, -1.0))
        aim(name, H, direction, yaw)

# Remaining functions describe footfall timing and the routes.
"""Trayectorias de locomoción en coordenadas Blender (Z arriba, frente −Y).

Uso: ``import suelo, trayectorias_tmp as tr``. Crear ``g = tr.Apoyos(nombre,
suelo.altura)`` y consultar ``g.pie(lado, distancia)`` y
``g.pelvis(distancia)``; lado es +1 para izquierda o -1 para derecha.
``g.pie`` devuelve (x, y, z, en_apoyo), donde z es la altura del suelo
correspondiente al punto de contacto, no la posición del tobillo. La función
``ruta(nombre, distancia)`` devuelve (x, y, rumbo), con rumbo positivo hacia
la derecha del personaje. ``g.duracion`` está expresada en segundos.

Los aterrizajes de escalera están en el centro de cada huella. El consumidor
debe desplazar el punto de contacto según la geometría del pie y resolver la
cinemática inversa de las piernas; este módulo no modifica el esqueleto.
"""

import math


PASO = 0.30
VELOCIDAD = 0.85
FPS = 30


def longitud(nombre):
    return 8.0 + math.pi / 2 if nombre == "giro" else 10.0


def ruta(nombre, distancia):
    """Posición (x,y) de Blender y rumbo alrededor de Z, por distancia."""
    s = max(0.0, min(float(distancia), longitud(nombre)))
    if nombre != "giro" or s <= 4.0:
        return 0.0, -s, 0.0
    a = s - 4.0
    if a <= math.pi / 2:
        return -1.0 + math.cos(a), -4.0 - math.sin(a), -a
    return -1.0 - (a - math.pi / 2), -5.0, -math.pi / 2


def _suave(t):
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


class Apoyos:
    """Apoyos alternos en coordenadas mundiales, calculados por distancia.

    altura(nombre,x,z) sigue la convención glTF de suelo.py. ``separacion``
    es la distancia lateral del punto de contacto al centro del cuerpo.
    Durante un apoyo el punto se mantiene fijo en el mundo; durante el vuelo
    sigue un arco que supera el terreno muestreado entre ambos apoyos.
    """

    def __init__(self, nombre, altura, separacion=0.10, velocidad=VELOCIDAD):
        self.nombre = nombre
        self.altura = altura
        self.separacion = separacion
        self.velocidad = velocidad
        self.longitud = longitud(nombre)
        self.duracion = self.longitud / velocidad
        self.eventos = {1: [], -1: []}
        self._arcos = {}
        self._alturas_pelvis = None
        distancias = self._aterrizajes()
        anterior = 0.0
        for i, destino in enumerate(distancias):
            lado = 1 if i % 2 == 0 else -1
            # En el instante de contacto el pie queda algo adelantado al cuerpo.
            fin = min(self.longitud, max(anterior + 0.06, destino - 0.12))
            inicio = anterior + 0.12 * (fin - anterior)
            self.eventos[lado].append((inicio, fin, destino))
            anterior = fin

    def _aterrizajes(self):
        if self.nombre != "escalera":
            n = int(self.longitud / PASO)
            valores = [PASO * i for i in range(1, n + 1)]
        else:
            # Alineación con huellas: subida 2.15..3.65, bajada 4.95..6.45.
            valores = [0.30, 0.60, 0.90, 1.20, 1.50, min(1.85, 1.995-foot_front)]
            valores += [2.0 + min(0.23, max(0.0, (0.30 + foot_back-foot_front)/2)) + 0.30 * i for i in range(6)]
            valores += [3.95, 4.25, 4.55]
            valores += [4.8 + min(0.23, max(0.0, (0.30 + foot_back-foot_front)/2) + 0.040) + 0.30 * i for i in range(6)]
            valores += [6.75 + 0.30 * i for i in range(11)]
        if not valores or self.longitud - valores[-1] > 0.12:
            valores.append(self.longitud)
        return valores

    def _punto(self, lado, s):
        x, y, angulo = ruta(self.nombre, s)
        # El vector lateral izquierdo es (cos(rumbo), sin(rumbo)).
        x += lado * self.separacion * math.cos(angulo)
        y += lado * self.separacion * math.sin(angulo)
        return x, y, float(self.altura(self.nombre, x, -y))

    def pie(self, lado, distancia):
        """Devuelve posición del punto de contacto y si está plantado."""
        if lado not in (-1, 1):
            raise ValueError("lado debe ser +1 (izquierdo) o -1 (derecho)")
        s = max(0.0, min(float(distancia), self.longitud))
        previo = self._punto(lado, 0.0)
        for inicio, fin, destino in self.eventos[lado]:
            siguiente = self._punto(lado, destino)
            if s < inicio:
                return (*previo, True)
            if s < fin:
                u = (s - inicio) / (fin - inicio)
                # Lift first, move over the riser, then lower onto the tread.
                # This avoids an unbounded arc when the toe starts very close
                # to the next vertical edge.
                v = _suave((u - 0.20) / 0.60)
                x = previo[0] + (siguiente[0] - previo[0]) * v
                y = previo[1] + (siguiente[1] - previo[1]) * v
                clave = (lado, destino)
                techo = self._arcos.get(clave)
                if techo is None:
                    techo = max(previo[2], siguiente[2])
                    for j in range(1, 30):
                        q = j / 30.0
                        xx = previo[0] + (siguiente[0] - previo[0]) * q
                        yy = previo[1] + (siguiente[1] - previo[1]) * q
                        techo = max(techo, float(self.altura(self.nombre, xx, -yy)))
                    techo += 0.07
                    self._arcos[clave] = techo
                if u < 0.20:
                    z = previo[2] + (techo-previo[2]) * _suave(u/0.20)
                elif u > 0.80:
                    z = techo + (siguiente[2]-techo) * _suave((u-0.80)/0.20)
                else:
                    z = techo
                return x, y, z, False
            previo = siguiente
        return (*previo, True)

    def balanceo(self, distancia):
        for lado in (1, -1):
            for inicio, fin, _ in self.eventos[lado]:
                if inicio <= distancia < fin:
                    u = (distancia-inicio)/(fin-inicio)
                    return -lado * 0.05 * math.sin(math.pi*u)
        return 0.0

    def rumbo_pie(self, lado, distancia):
        previo = 0.0
        for inicio, fin, destino in self.eventos[lado]:
            a = ruta(self.nombre, previo)[2]
            if distancia < inicio:
                return a
            if distancia < fin:
                b = ruta(self.nombre, destino)[2]
                return a + (b-a)*_suave((distancia-inicio)/(fin-inicio))
            previo = destino
        return ruta(self.nombre, previo)[2]

    def pelvis(self, distancia):
        """Devuelve (x,y,z,rumbo); z es altura suavizada del suelo, sin offset.

        Añadir a z la altura de reposo de la pelvis, ajustando si hace falta
        para que ambas piernas alcancen los contactos.
        """
        x, y, angulo = ruta(self.nombre, distancia)
        # Convolución triangular muestreada y posterior interpolación: la
        # trayectoria es continua incluso en los bordes de los escalones.
        resolucion = 0.03
        if self._alturas_pelvis is None:
            n = int(math.ceil(self.longitud / resolucion)) + 1
            alturas = []
            for i in range(n):
                total = 0.0
                for j in range(-10, 11):
                    px, py, _ = ruta(self.nombre, i * resolucion + j * resolucion)
                    total += (11 - abs(j)) * float(self.altura(self.nombre, px, -py))
                alturas.append(total / 121.0)
            self._alturas_pelvis = alturas
        indice = max(0.0, min(float(distancia), self.longitud)) / resolucion
        i = int(indice)
        f = indice - i
        hs = self._alturas_pelvis
        h = hs[i] * (1.0 - f) + hs[min(i + 1, len(hs) - 1)] * f
        return x, y, h, angulo

# Sole footprint: sampling heel and toe keeps the shoe above height-field edges.
foot_front = max(foot_info[s]['front'] for s in ('l','r'))
foot_back = max(foot_info[s]['back'] for s in ('l','r'))
def ground_for_foot(name, x, z):
    if name == 'giro':
        return 0.0
    return max(float(suelo.altura(name,x,z+offset)) for offset in
               (-foot_back, -0.5*foot_back, 0, 0.5*foot_front, foot_front))

for name in ('recto', 'giro', 'rampa', 'escalera', 'irregular'):
    if arm.animation_data:
        arm.animation_data_clear()
    for action in list(bpy.data.actions):
        bpy.data.actions.remove(action)
    for p in pose:
        p.matrix_basis.identity()
    bpy.context.view_layer.update()
    gait = Apoyos(name, ground_for_foot, separacion=abs(foot_info['l']['lateral']))
    # Allow time for the last swing and a stable finish.
    frames = int(math.ceil(gait.duracion*30))+1
    scene.frame_start = 1
    scene.frame_end = frames
    pelvis_rest = W @ rest['pelvis'].translation
    for frame in range(1, frames+1):
        scene.frame_set(frame)
        s = min(gait.longitud, (frame-1)*gait.velocidad/30.0)
        x,y,height,yaw = gait.pelvis(s)
        sway = gait.balanceo(s)
        x += sway * math.cos(yaw)
        y += sway * math.sin(yaw)
        feet = {}
        for side, label in ((1,'l'),(-1,'r')):
            fx, fy, fz, planted = gait.pie(side,s)
            feet[label] = (Vector((fx,fy,fz+foot_info[label]['height'])), planted)
        # Keep both knees slightly bent and lower the pelvis if the supporting
        # foot is far below it on a stair.
        base_offset = height - 0.09
        R = Matrix.Rotation(yaw, 4, 'Z')
        root_translation = Vector((x,y,base_offset))
        T = Matrix.Translation(root_translation) @ Matrix.Translation(pelvis_rest) @ R @ Matrix.Translation(-pelvis_rest)
        for label in ('l','r'):
            H = T @ rest_world('thigh_'+label)
            A = feet[label][0]
            length = ((rest_world('calf_'+label)-rest_world('thigh_'+label)).length +
                      (rest_world('foot_'+label)-rest_world('calf_'+label)).length) * 0.995
            horizontal = math.hypot(H.x-A.x,H.y-A.y)
            maxheight = math.sqrt(max(0.01,length*length-horizontal*horizontal))
            base_offset -= max(0, H.z-A.z-maxheight)
            root_translation.z = base_offset
            T = Matrix.Translation(root_translation) @ Matrix.Translation(pelvis_rest) @ R @ Matrix.Translation(-pelvis_rest)
        pose['pelvis'].matrix = Wi @ T @ W @ rest['pelvis']
        bpy.context.view_layer.update()
        for label in ('l','r'):
            A, planted = feet[label]
            two_bone(label, A, yaw)
            set_foot(label,A,gait.rumbo_pie(1 if label=='l' else -1,s),0.0)
        strength = min(1.0, s/0.4, max(0.0,(gait.longitud-s)/0.4))
        arms(yaw, 2*math.pi*s/(2*PASO), strength)
        for bone_name in ('pelvis','thigh_l','calf_l','foot_l','thigh_r','calf_r','foot_r',
                          'upperarm_l','lowerarm_l','upperarm_r','lowerarm_r'):
            p = pose[bone_name]
            p.keyframe_insert('rotation_quaternion', frame=frame, group=bone_name)
            if bone_name == 'pelvis':
                p.keyframe_insert('location', frame=frame, group=bone_name)
    act = arm.animation_data.action
    act.name = 'Caminar_'+name
    for fc in act.fcurves:
        for key in fc.keyframe_points:
            key.interpolation = 'LINEAR'
    bpy.ops.export_scene.gltf(filepath=os.path.abspath('caminar_'+name+'.glb'),
                              export_format='GLB', export_animations=True,
                              export_frame_range=True, export_force_sampling=True)
    print('EXPORTADO', name, frames, 'frames', flush=True)
