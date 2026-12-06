# Referencia procedural (NO compite): marcha por IK con patrón de fases declarado y un ataque por claves.
# Sirve para calibrar umbrales y como base de los defectos sembrados. Se usa como si fuera un anim_script.py:
#   blender -b rig.blend -P referencia_proc.py -P medir.py -- <accion> <ficha.json> <out> ...
# Variables de entorno opcionales: REF_V (m/s), REF_T (s por ciclo), REF_DUTY, REF_PATRON (nombre en metricas_anim.PATRONES)
import json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bpy
from mathutils import Vector, Euler
import metricas_anim as ma

a = sys.argv[sys.argv.index('--') + 1:]
accion, ficha = a[0], json.load(open(a[1], encoding='utf-8'))
arm = bpy.data.objects['rig']
sc = bpy.context.scene
Hgt = ficha['size_m']['height']
fam = ficha['gait_family'].split(':')[0].strip()
if fam.startswith('gorilla'):
    fam = 'quadruped'
act = bpy.data.actions.new(accion)
arm.animation_data_create().action = act
bpy.context.view_layer.objects.active = arm
arm.select_set(True)


def ik_chain(chain):
    """Hueso efector (el último de la cadena por encima de 12 cm, o el penúltimo) y nº de huesos de la cadena IK."""
    b = None
    for nm in chain:
        tl = arm.matrix_world @ arm.data.bones[nm].tail_local
        if tl.z >= 0.025:
            b = nm
    if b is None:
        b = chain[-2]
    i = chain.index(b)
    return b, (i if chain[0].startswith(('coxa', 'clavicle')) else i + 1)


if accion in ('walk', 'run'):
    v = float(os.environ.get('REF_V', {'walk': 0.6, 'run': 1.6}[accion] * (Hgt / 1.5) ** 0.5))
    T = float(os.environ.get('REF_T', {'walk': 1.2, 'run': 0.6}[accion]))
    duty = float(os.environ.get('REF_DUTY', {'walk': 0.7, 'run': 0.45}[accion]))
    pat_nm = os.environ.get('REF_PATRON', {('hexapod', 'walk'): 'tripod', ('hexapod', 'run'): 'tripod',
                                          ('quadruped', 'walk'): 'lateral_sequence_walk', ('quadruped', 'run'): 'trot'}[(fam, accion)])
    pat = ma.PATRONES[fam][pat_nm]
    if os.environ.get('REF_FASES'):          # solo para defectos sembrados: fases a mano, JSON {pie: fase}
        pat = json.loads(os.environ['REF_FASES'])
    N = int(round(T * 24))
    pies = {}
    for k, l in ficha['legs'].items():
        key = k if fam == 'hexapod' else ('HL' if l['side'] == 'left' else 'HR') if ficha.get('hands') else k
        pies[key] = l['chain']
    for k, h in ficha.get('hands', {}).items():
        arm_chain = next(x['chain'] for x in ficha['arms'].values() if x['side'] == h['side'])
        pies['FL' if h['side'] == 'left' else 'FR'] = arm_chain
    L = v * T * duty            # recorrido del pie en apoyo (marco local)
    lift = 0.06 * Hgt if accion == 'walk' else 0.10 * Hgt
    zoff = float(os.environ.get('REF_ZOFF', 0.0))
    bpy.ops.object.mode_set(mode='POSE')
    for key, chain in pies.items():
        b, n = ik_chain(chain)
        rest = arm.matrix_world @ arm.data.bones[b].tail_local
        tgt = bpy.data.objects.new('tgt_' + key, None); sc.collection.objects.link(tgt)
        c = arm.pose.bones[b].constraints.new('IK'); c.target = tgt; c.chain_count = n; c.use_tail = True
        ph0 = pat.get(key, 0.0)
        for f in range(N + 1):
            ph = (f / N - ph0 + duty / 2) % 1.0          # 0..duty = apoyo (centro del apoyo en ph0)
            if ph < duty:
                s = ph / duty                             # 0 -> 1
                y = -L / 2 + L * s
                z = 0.0
            else:
                s = (ph - duty) / (1 - duty)
                y = L / 2 - L * (0.5 - 0.5 * math.cos(math.pi * s))
                z = lift * math.sin(math.pi * s)
            tgt.location = (rest.x, rest.y + y, rest.z + z + zoff)
            tgt.keyframe_insert('location', frame=1 + f)
        for fc in tgt.animation_data.action.fcurves:
            for kp in fc.keyframe_points:
                kp.interpolation = 'LINEAR'
    # bamboleo vertical de la raíz (2 veces por ciclo)
    root = arm.pose.bones[ficha['root_bone']]
    for f in range(N + 1):
        root.location = (0, 0, 0)
        root.keyframe_insert('location', frame=1 + f)
    for pb in arm.pose.bones:
        pb.bone.select = True
    bpy.ops.nla.bake(frame_start=1, frame_end=1 + N, only_selected=True, visual_keying=True, clear_constraints=True,
                     use_current_action=True, bake_types={'POSE'})
    bpy.ops.object.mode_set(mode='OBJECT')
    for o in [o for o in sc.objects if o.name.startswith('tgt_')]:
        bpy.data.objects.remove(o)
    act = arm.animation_data.action
    act.name = accion
    act['speed_mps'] = v
else:
    # ataque: un hueso hace anticipación (atrás), golpe (adelante) y recuperación; claves con suavizado Bezier
    spec = {'criatura-1': ('prothorax', 'X', -25, 40), 'criatura-3': ('arm_upper.R', 'X', -70, 60),
            'criatura-5': ('upper_arm.R', 'X', -80, 60)}[ficha['id']]
    nm, ax, wind, hit = spec
    pb = arm.pose.bones[nm]; pb.rotation_mode = 'XYZ'
    N = 36
    claves = [(0, 0), (10, wind), (16, hit), (22, hit), (N, 0)]
    if os.environ.get('REF_SIN_ANTIC'):
        claves = [(0, 0), (10, 0), (16, hit), (22, hit), (N, 0)]
    i = 'XYZ'.index(ax)
    for f, ang in claves:
        e = [0, 0, 0]; e[i] = math.radians(ang)
        pb.rotation_euler = Euler(e, 'XYZ')
        pb.keyframe_insert('rotation_euler', frame=1 + f)
    act['speed_mps'] = 0.0
act.use_frame_range = True
act.frame_start, act.frame_end = 1, 1 + N
sc.frame_start, sc.frame_end = 1, 1 + N
sc.render.fps = 24
print('REFERENCIA OK', accion, 'N', N)
