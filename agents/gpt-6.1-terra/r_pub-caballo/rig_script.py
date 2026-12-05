import bpy
import math
import os
from mathutils import Vector

# Las coordenadas de diseño usan el convenio del archivo de entrada: Y arriba,
# Z adelante y X positivo a la izquierda del caballo.
HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=os.path.join(HERE, 'malla.glb'))
meshes = [o for o in bpy.context.scene.objects if o.type == 'MESH']
if not meshes:
    raise RuntimeError('malla.glb no contiene mallas')

def point(p):
    return Vector((p[0], -p[2], p[1]))

def smooth(a, b, x):
    t = max(0.0, min(1.0, (x-a)/(b-a)))
    return t*t*(3.0-2.0*t)

armdata = bpy.data.armatures.new('Esqueleto')
arm = bpy.data.objects.new('Esqueleto', armdata)
bpy.context.collection.objects.link(arm)
bpy.context.view_layer.objects.active = arm
arm.select_set(True)
bpy.ops.object.mode_set(mode='EDIT')

# Cada cadena es continua; las ramas salen de los huesos del tronco.
def chain(names, points, parent=None):
    previous = parent
    for i, name in enumerate(names):
        bone = armdata.edit_bones.new(name)
        bone.head, bone.tail = point(points[i]), point(points[i+1])
        if previous:
            bone.parent = armdata.edit_bones[previous]
            bone.use_connect = (bone.head - bone.parent.tail).length < 1e-5
        previous = name

body_names = ['pelvis', 'columna_1', 'columna_2', 'cuello_1', 'cuello_2', 'cabeza', 'hocico']
body_points = [(0,.95,-.62), (0,.94,-.30), (0,.94,.03), (0,1.00,.29),
               (0,1.24,.46), (0,1.42,.62), (0,1.25,.91), (0,1.22,1.01)]
chain(body_names, body_points)
tail_names = ['cola_1', 'cola_2', 'cola_3']
tail_points = [(0,1.05,-.82), (0,.96,-.94), (0,.77,-.96), (0,.59,-.95)]
chain(tail_names, tail_points, 'pelvis')
legs = {}
for side, sign in [('L',1), ('R',-1)]:
    for part in ('delantera', 'trasera'):
        if part == 'delantera':
            pts = [(sign*.19,.98,.31), (sign*.19,.60,.32),
                   (sign*.215,.35,.35), (sign*.215,.12,.35), (sign*.215,.035,.39)]
            parent = 'columna_2'
        else:
            pts = [(sign*.18,.95,-.64), (sign*.18,.68,-.68),
                   (sign*.18,.48,-.77), (sign*.18,.15,-.77), (sign*.18,.035,-.72)]
            parent = 'pelvis'
        names = [part+'_'+n+'.'+side for n in ('superior','media','cana','casco')]
        chain(names, pts, parent)
        legs[(part, side)] = (names, pts)
bpy.ops.object.mode_set(mode='OBJECT')

# Proyección sobre el eje de una cadena: en torno a cada articulación se
# interpola suavemente entre los dos huesos vecinos, evitando bisagras duras.
def chain_weights(p, names, pts, blend=.10):
    best = None
    for i in range(len(names)):
        a, b = Vector(pts[i]), Vector(pts[i+1])
        v = b-a
        t = max(0., min(1., (p-a).dot(v)/v.length_squared))
        d = (p-(a+t*v)).length_squared
        if best is None or d < best[0]:
            best = (d, i, t, v.length)
    _, i, t, length = best
    # El ancho de transición es una distancia física, no una fracción fija.
    start_width = min(.45, blend/length)
    end_width = min(.45, blend/length)
    if i > 0 and t < start_width:
        other = .5 * (1-smooth(0, start_width, t))
        return {names[i-1]:other, names[i]:1-other}
    if i < len(names)-1 and t > 1-end_width:
        other = .5 * smooth(1-end_width, 1, t)
        return {names[i]:1-other, names[i+1]:other}
    return {names[i]:1.0}

def add(dst, src, factor):
    for key, val in src.items():
        dst[key] = dst.get(key, 0.) + factor*val

all_names = body_names + tail_names + [n for names, pts in legs.values() for n in names]
for obj in meshes:
    # El espacio del esqueleto coincide con el mundo, independientemente de
    # la transformación que el importador haya asignado a la malla.
    groups = {n:obj.vertex_groups.new(name=n) for n in all_names}
    for v in obj.data.vertices:
        q = obj.matrix_world @ v.co
        p = Vector((q.x, q.z, -q.y))
        x, y, z = p
        # Cola central, separada lateralmente de las patas traseras.
        tail = smooth(.82,.94,-z)
        tail *= 1-smooth(.075,.16,abs(x))
        tail *= smooth(.48,.61,y)
        # Los miembros dominan debajo del vientre, y se incorporan al tronco
        # de forma gradual en hombros y caderas.
        limb_height = 1-smooth(.55,.91,y)
        front_zone = 1-smooth(.11,.35,abs(z-.33))
        back_center = -.77 + .13*smooth(.48,.95,y)
        back_zone = 1-smooth(.11,.35,abs(z-back_center))
        front = limb_height*front_zone
        back = limb_height*back_zone
        leg_total = max(front, back)*(1-tail)
        # Una mezcla estrecha en el plano medio evita discontinuidades en la
        # superficie de unión entre las dos extremidades.
        left = smooth(-.045,.045,x)
        weights = {}
        add(weights, chain_weights(p, body_names, body_points, .14), (1-tail)*(1-leg_total))
        add(weights, chain_weights(p, tail_names, tail_points, .09), tail)
        total_zone = front+back
        if total_zone > 1e-8:
            for part, zone in [('delantera',front), ('trasera',back)]:
                for side, fraction in [('L',left), ('R',1-left)]:
                    names, pts = legs[(part,side)]
                    add(weights, chain_weights(p,names,pts,.085), leg_total*zone/total_zone*fraction)
        # glTF admite como máximo cuatro influencias. Se renormaliza después
        # de descartar las de menor contribución.
        influences = sorted(((n,w) for n,w in weights.items() if w>1e-8), key=lambda nw:(-nw[1],nw[0]))[:4]
        total = sum(w for n,w in influences)
        if total <= 0:
            raise RuntimeError('Vértice sin pesos')
        for n,w in influences:
            groups[n].add([v.index], w/total, 'REPLACE')
    world = obj.matrix_world.copy()
    obj.parent = arm
    obj.matrix_world = world
    mod = obj.modifiers.new('Piel', 'ARMATURE')
    mod.object = arm
    mod.use_vertex_groups = True

bpy.ops.object.select_all(action='DESELECT')
arm.select_set(True)
for o in meshes:
    o.select_set(True)
bpy.context.view_layer.objects.active = arm
bpy.ops.export_scene.gltf(filepath=os.path.join(HERE,'rig.glb'), export_format='GLB',
                          use_selection=True, export_animations=False,
                          export_apply=False, export_yup=True, export_leaf_bone=True)
print('RIG OK:', len(meshes), 'mallas,', len(armdata.bones), 'huesos')
