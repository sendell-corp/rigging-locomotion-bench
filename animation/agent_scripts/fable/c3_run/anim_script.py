# anim_script.py -- "run" for criatura-3 (centaur): in-place transverse gallop (left lead), 12 frames @ 24 fps.
# Usage: blender -b rig.blend -P anim_script.py
#
# Everything is computed procedurally (own FK/IK in plain Python) and written as one key per frame on every
# pose bone, so there is nothing left to bake: no constraints, no drivers, no helper objects.
#
# Conventions: armature space, forward = -Y, up = +Z, left = +X.  All leg / horse-body motion is a rotation about
# the X axis ("pitch"; positive = nose down, i.e. a bone hanging down swings backwards), so the feet never leave
# their sagittal plane and cannot slide sideways.
import math

try:
    import bpy
except ImportError:  # allows the maths below to be imported and checked outside Blender
    bpy = None

ACTION_NAME = "run"
FPS = 24
N = 12                    # cycle length in frames (0.5 s per stride)
SPEED = 5.0               # m/s, declared as action["speed_mps"]
VF = SPEED / FPS          # ground travel per frame
STANCE = 3                # frames each hoof stays planted
SWEEP = VF * STANCE       # distance the planted hoof travels under the body
EPS_GROUND = 0.0005       # sole rests half a millimetre above z = 0
SHIFT = 1.0               # the cycle starts in the flight phase (first hoof lands on frame 1 + SHIFT)

# touch-down time of each hoof: trailing hind, leading hind, trailing fore, leading fore, then flight.
# All timings below (td, T_*) are in gait time; the keyed frame is 1 + SHIFT + gait time.
LEGS = {
    "HR": dict(kind="hind", td=0, chain=["hind_thigh.R", "hind_shin.R", "hind_cannon.R", "hind_hoof.R", "hind_toe.R"]),
    "HL": dict(kind="hind", td=1, chain=["hind_thigh.L", "hind_shin.L", "hind_cannon.L", "hind_hoof.L", "hind_toe.L"]),
    "FR": dict(kind="fore", td=4, chain=["fore_upper.R", "fore_lower.R", "fore_cannon.R", "fore_hoof.R", "fore_toe.R"]),
    "FL": dict(kind="fore", td=6, chain=["fore_upper.L", "fore_lower.L", "fore_cannon.L", "fore_hoof.L", "fore_toe.L"]),
}
KIND = {
    # centre: mid-stance position of the coffin joint relative to the rest hip (m, -Y = ahead)
    # swing1..3: extra joint travel in swing; fold: knee (fore) / stifle (hind); flex4 / flex5: pastern and hoof curl
    # sink: how far the pastern gives under load at mid-stance (the hoof itself stays put)
    # late5: fraction of the swing the hoof waits before curling, so the toe does not dig in at lift-off
    # (the swing values were grid-searched: hoof clear of the ground on every swing frame, smoothest joint paths)
    "fore": dict(centre=-0.04, sink=math.radians(6), swing1=math.radians(20), swing2=math.radians(30),
                 fold=math.radians(90), flex4=math.radians(26), flex5=math.radians(30), late5=0.12),
    "hind": dict(centre=-0.04, sink=math.radians(8), swing1=math.radians(20), fold=math.radians(100),
                 flick=math.radians(0), swing3=math.radians(20), flex4=math.radians(22), flex5=math.radians(38),
                 late5=0.05),
}

# horse body
DROP = 0.045                        # the running body rides lower than the rest pose
NOSE_DOWN = math.radians(4.0)       # ... and a little downhill, so the (shorter) fore legs get room to sweep
BOB = 0.035                         # vertical bounce amplitude; apex in the middle of the flight phase
T_APEX = 10.5
PITCH = math.radians(5.0)           # rocking: nose up when the hinds carry, nose down when the fores carry
T_NOSE_UP = 1.75
FLEX = math.radians(6.0)            # spine rounds in the gathered flight phase and hollows in the reach
T_GATHER = 10.5
# human half
LEAN = (math.radians(6), math.radians(10), math.radians(12))    # torso1..3 forward lean (world)
TWIST = math.radians(7)
ARM_SWING = math.radians(32)
ARM_BIAS = math.radians(8)
ARM_ADD = math.radians(5)
ELBOW = math.radians(85)
T_ARM = 4.5


# ------------------------------------------------------------------------------------------- tiny linear algebra
def rx(a):
    c, s = math.cos(a), math.sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


IDENT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def mm(a, b):
    return tuple(tuple(a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] for j in range(3)) for i in range(3))


def mv(a, v):
    return (a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
            a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
            a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2])


def tr(a):
    return tuple(tuple(a[j][i] for j in range(3)) for i in range(3))


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def quat(m):
    t = m[0][0] + m[1][1] + m[2][2]
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        q = (0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        q = ((m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        q = ((m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
        q = ((m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s)
    n = math.sqrt(sum(c * c for c in q))
    q = tuple(c / n for c in q)
    return q if q[0] >= 0.0 else tuple(-c for c in q)


def rot2(a, p):
    """rotate the (y, z) pair p by angle a -- the planar action of rx(a)"""
    c, s = math.cos(a), math.sin(a)
    return (p[0] * c - p[1] * s, p[0] * s + p[1] * c)


def ang(p):
    return math.atan2(p[1], p[0])


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def smooth(x):
    x = 0.0 if x < 0.0 else 1.0 if x > 1.0 else x
    return x * x * (3.0 - 2.0 * x)


def bump(u, end=1.0, skew=0.0):
    """0 -> 1 -> 0 with zero slope at both ends; finished at u = end; skew > 0 puts the peak earlier"""
    x = u / end
    if x <= 0.0 or x >= 1.0:
        return 0.0
    w = x + skew * x * (1.0 - x)
    return math.sin(math.pi * w) ** 2


def wave(t, t_peak):
    return math.cos(2.0 * math.pi * (t - t_peak) / N)


# ------------------------------------------------------------------------------------------------------ rig data
class Rig:
    """rest data: bones = {name: (parent, R_rest 3x3, head, tail)} in armature space, parents listed first"""

    def __init__(self, bones, soles):
        self.order = [b[0] for b in bones]
        self.parent = {b[0]: b[1] for b in bones}
        self.R = {b[0]: b[2] for b in bones}
        self.head = {b[0]: b[3] for b in bones}
        self.tail = {b[0]: b[4] for b in bones}
        self.legs = {}
        for key, cfg in LEGS.items():
            ch = cfg["chain"]
            J = [self.head[n] for n in ch] + [self.tail[ch[-1]]]
            seg = [(J[i + 1][1] - J[i][1], J[i + 1][2] - J[i][2]) for i in range(5)]
            sole = soles.get(key) or [(-0.115, -J[4][2]), (0.11, -J[4][2])]
            self.legs[key] = dict(cfg, J=J, seg=seg, sole=sole, **KIND[cfg["kind"]])


def sole_points(verts, toe_of_leg):
    """(y, z) of the vertices that follow each toe bone, relative to that bone's head.
    verts: iterable of (co, {group_name: weight})"""
    out = {k: [] for k in toe_of_leg}
    for co, w in verts:
        for key, (toe, head) in toe_of_leg.items():
            if w.get(toe, 0.0) >= 0.3:
                out[key].append((co[1] - head[1], co[2] - head[2]))
    return out


# ------------------------------------------------------------------------------------------------------ the gait
def body(rig, t):
    """horse body: rocks about the middle of the back, bounces, and flexes its spine"""
    rest = rig.head
    th = NOSE_DOWN - PITCH * wave(t, T_NOSE_UP)
    psi = FLEX * wave(t, T_GATHER)
    a = {"pelvis": th - psi / 2, "spine1": th - psi / 6, "spine2": th + psi / 6, "spine3": th + psi / 2}
    D = {k: rx(v) for k, v in a.items()}
    head = {"spine2": add(rest["spine2"], (0.0, 0.0, -DROP + BOB * wave(t, T_APEX)))}
    head["spine1"] = sub(head["spine2"], mv(D["spine1"], sub(rest["spine2"], rest["spine1"])))
    head["pelvis"] = sub(head["spine1"], mv(D["pelvis"], sub(rest["spine1"], rest["pelvis"])))
    head["spine3"] = add(head["spine2"], mv(D["spine2"], sub(rest["spine3"], rest["spine2"])))
    return D, head, a


def two_bone(H, F, la, lb):
    """planar two-bone IK; the middle joint is kept on the +Y (rear) side of the line H -> F"""
    dy, dz = F[0] - H[0], F[1] - H[1]
    d = math.hypot(dy, dz)
    ratio = d / (la + lb)
    dc = min(max(d, abs(la - lb) * 1.001 + 1e-4), (la + lb) * 0.9995)
    if dc != d:
        F = (H[0] + dy * dc / d, H[1] + dz * dc / d)
    c = (la * la + dc * dc - lb * lb) / (2.0 * la * dc)
    a = math.atan2(dz, dy) + math.acos(max(-1.0, min(1.0, c)))
    E = (H[0] + la * math.cos(a), H[1] + la * math.sin(a))
    return E, F, ratio


def stance_angles(rig, leg, t, tau):
    """IK with the hoof planted `tau` frames after touch-down: pitch deltas (about X, relative to rest) of the
    five bones.  The hoof is rigid and is carried backwards at ground speed; only the pastern gives under load."""
    D, head, _ = body(rig, t)
    par = rig.parent[leg["chain"][0]]
    hip = add(head[par], mv(D[par], sub(leg["J"][0], rig.head[par])))
    H = (hip[1], hip[2])
    p1, p2, p3, p4, _ = leg["seg"]
    y4 = leg["J"][0][1] + leg["centre"] - 0.5 * SWEEP + VF * tau
    z4 = EPS_GROUND - min(q[1] for q in leg["sole"])
    th4 = -leg["sink"] * math.sin(math.pi * tau / STANCE) ** 2
    f = rot2(th4, p4)
    F = (y4 - f[0], z4 - f[1])                                        # fetlock
    if leg["kind"] == "fore":       # upper | forearm + cannon (knee locked)
        A, B = p1, (p2[0] + p3[0], p2[1] + p3[1])
    else:                           # thigh + shin | cannon, hock points back
        A, B = (p1[0] + p2[0], p1[1] + p2[1]), p3
    E, F, ratio = two_bone(H, F, math.hypot(*A), math.hypot(*B))
    thA = wrap(ang((E[0] - H[0], E[1] - H[1])) - ang(A))
    thB = wrap(ang((F[0] - E[0], F[1] - E[1])) - ang(B))
    ths = [thA, thB, thB, th4, 0.0] if leg["kind"] == "fore" else [thA, thA, thB, th4, 0.0]
    return ths, ratio


def leg_angles(rig, leg, t):
    """stance: IK.  swing: joint-space Hermite from the lift-off pose to the next touch-down pose, matching the
    joint velocities at both ends (so nothing snaps), plus smooth fold/unfold bumps that pick the hoof up."""
    tau = (t - leg["td"]) % N
    if tau <= STANCE:
        return stance_angles(rig, leg, t, tau)
    T = float(N - STANCE)
    u = (tau - STANCE) / T
    t0 = t - (tau - STANCE)
    h = 1e-3
    a0 = stance_angles(rig, leg, t0, STANCE)[0]
    b0 = stance_angles(rig, leg, t0 - h, STANCE - h)[0]
    a1 = stance_angles(rig, leg, t0 + T, 0.0)[0]
    b1 = stance_angles(rig, leg, t0 + T + h, h)[0]
    u2, u3 = u * u, u * u * u
    out = []
    for i in range(5):
        m0, m1 = (a0[i] - b0[i]) / h * T, (b1[i] - a1[i]) / h * T
        out.append((2 * u3 - 3 * u2 + 1) * a0[i] + (u3 - 2 * u2 + u) * m0 + (-2 * u3 + 3 * u2) * a1[i] + (u3 - u2) * m1)
    if leg["kind"] == "fore":       # upper swings forward, knee folds the cannon back under the forearm
        lift = -leg["swing2"] * bump(u, 1.0, 0.10)
        out[0] -= leg["swing1"] * bump(u, 1.0, 0.15)
        out[1] += lift
        out[2] += lift + leg["fold"] * bump(u, 0.94, 0.25)
    else:                           # hip flexes, the stifle folds, the cannon first flicks up behind, then reaches
        prot = -leg["swing1"] * bump(u, 1.0, 0.10)
        out[0] += prot
        out[1] += prot + leg["fold"] * bump(u, 1.0, 0.20)
        out[2] += leg["flick"] * bump(u, 0.62, 0.10) - leg["swing3"] * bump(u - 0.30, 0.70, 0.0)
    d5 = leg["late5"]               # the hoof curls a moment after it has left the ground
    out[3] += leg["flex4"] * bump(u, 0.88, 0.30)
    out[4] += leg["flex5"] * bump(u - d5, 0.88 - d5, 0.35)
    return out, 0.0


def pose(rig, t):
    """world-space delta rotation of every bone (posed = D @ rest) and the world translation of the root"""
    t = t - SHIFT
    D, head, a = body(rig, t)
    a_pel, a_s3 = a["pelvis"], a["spine3"]
    root_move = sub(head["pelvis"], rig.head["pelvis"])

    # --- legs
    ratios = {}
    for key, leg in rig.legs.items():
        ths, ratios[key] = leg_angles(rig, leg, t)
        for name, th_ in zip(leg["chain"], ths):
            D[name] = rx(th_)

    # --- human torso: stays fairly upright over the rocking horse body, leans into the run, counter-twists the arms
    tw = TWIST * wave(t, T_ARM)             # > 0: right shoulder forward
    D["torso1"] = mm(rz(0.2 * tw), rx(0.55 * a_s3 + LEAN[0]))
    D["torso2"] = mm(rz(0.6 * tw), rx(0.25 * a_s3 + LEAN[1]))
    D["torso3"] = mm(rz(tw), rx(0.10 * a_s3 + LEAN[2]))
    D["neck1"] = mm(rz(0.5 * tw), rx(0.06 * a_s3 + 0.7 * LEAN[2]))
    D["neck2"] = mm(rz(0.2 * tw), rx(0.03 * a_s3 + 0.45 * LEAN[2]))
    nod = math.radians(1.5) * wave(t, 6.5)
    D["head"] = rx(0.25 * LEAN[2] + nod)
    D["head_end"] = D["head"]

    # --- arms pump like a runner's, once per stride, right arm forward while the leading (left) fore reaches
    for side, sgn in ((".R", -1.0), (".L", 1.0)):
        sw = ARM_BIAS + sgn * ARM_SWING * wave(t, T_ARM)             # < 0 = forward
        el = ELBOW - sgn * math.radians(14) * wave(t, T_ARM + 0.6)   # elbow closes as the arm comes forward
        base = mm(D["torso3"], rx(sw))
        add_ = ry(sgn * ARM_ADD)
        D["clavicle" + side] = mm(D["torso3"], rx(0.12 * sw))
        D["arm_upper" + side] = mm(base, add_)
        D["arm_lower" + side] = mm(mm(base, rx(-el)), add_)
        D["hand" + side] = mm(mm(base, rx(-el - math.radians(6))), add_)
        D["hand_end" + side] = mm(mm(base, rx(-el - math.radians(16))), add_)

    # --- tail streams out behind and whips with a delay down the chain
    for i, name in enumerate(("tail1", "tail2", "tail3", "tail4", "tail_end")):
        lift = math.radians((14, 26, 38, 46, 50)[i])
        wag = math.radians((4, 7, 10, 13, 15)[i]) * wave(t, 3.0 + 0.8 * i)
        D[name] = rx(a_pel + lift + wag)

    return D, root_move, ratios


def local_channels(rig, D, root_move):
    """pose-bone channels: {bone: quaternion} and the root's location in its own rest frame"""
    out = {}
    for name in rig.order:
        par = rig.parent[name]
        if name not in D:
            D[name] = D[par] if par else IDENT
        R = rig.R[name]
        rel = mm(tr(D[par]), D[name]) if par else D[name]
        out[name] = quat(mm(tr(R), mm(rel, R)))
    root = rig.order[0]
    return out, mv(tr(rig.R[root]), root_move)


def all_frames(rig):
    """channels for frames 1 .. N+1 (frame N+1 repeats frame 1 exactly)"""
    frames = []
    for i in range(N + 1):
        D, move, _ = pose(rig, float(i % N))
        q, loc = local_channels(rig, D, move)
        if frames:                              # keep quaternion signs continuous
            prev = frames[-1][0]
            for name, v in q.items():
                if sum(a * b for a, b in zip(v, prev[name])) < 0.0:
                    q[name] = tuple(-c for c in v)
        frames.append((q, loc))
    frames[N] = frames[0]
    return frames


# ------------------------------------------------------------------------------------------------------- Blender
def rig_from_blender(rig_ob):
    bones = []
    for b in rig_ob.data.bones:                 # parents always come first in this collection
        m = b.matrix_local
        R = tuple(tuple(m[i][j] for j in range(3)) for i in range(3))
        bones.append((b.name, b.parent.name if b.parent else None, R, tuple(b.head_local), tuple(b.tail_local)))
    soles = {}
    body = next((o for o in bpy.data.objects if o.type == 'MESH' and any(
        md.type == 'ARMATURE' and md.object == rig_ob for md in o.modifiers)), None)
    if body is not None:
        to_arm = rig_ob.matrix_world.inverted() @ body.matrix_world
        names = {g.index: g.name for g in body.vertex_groups}
        toes = {k: (c["chain"][4], tuple(rig_ob.data.bones[c["chain"][4]].head_local)) for k, c in LEGS.items()}
        wanted = {v[0] for v in toes.values()}
        verts = []
        for v in body.data.vertices:
            w = {names[g.group]: g.weight for g in v.groups if names.get(g.group) in wanted}
            if w:
                verts.append((tuple(to_arm @ v.co), w))
        soles = sole_points(verts, toes)
    return Rig(bones, soles)


def build_action():
    rig_ob = bpy.data.objects["rig"]
    scene = bpy.context.scene
    scene.render.fps, scene.render.fps_base = FPS, 1.0
    scene.frame_start, scene.frame_end = 1, N

    rig = rig_from_blender(rig_ob)
    frames = all_frames(rig)

    old = bpy.data.actions.get(ACTION_NAME)
    if old is not None:
        bpy.data.actions.remove(old)
    act = bpy.data.actions.new(ACTION_NAME)
    act.use_fake_user = True

    def curve(bone, prop, index, values):
        fc = act.fcurves.new('pose.bones["%s"].%s' % (bone, prop), index=index, action_group=bone)
        fc.keyframe_points.add(len(values))
        for i, (kp, val) in enumerate(zip(fc.keyframe_points, values)):
            kp.co = (float(i + 1), val)
            kp.interpolation = 'LINEAR'
        fc.update()

    root = rig.order[0]
    for name in rig.order:
        pb = rig_ob.pose.bones[name]
        if pb.rotation_mode != 'QUATERNION':
            pb.rotation_mode = 'QUATERNION'
        for k in range(4):
            curve(name, "rotation_quaternion", k, [f[0][name][k] for f in frames])
    for k in range(3):
        curve(root, "location", k, [f[1][k] for f in frames])

    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    try:
        act.use_cyclic = True
    except AttributeError:
        pass
    act["speed_mps"] = float(SPEED)

    if rig_ob.animation_data is None:
        rig_ob.animation_data_create()
    rig_ob.animation_data.action = act
    scene.frame_set(1)
    print("anim_script: action '%s' frames 1..%d, speed_mps=%.3f" % (act.name, 1 + N, SPEED))


if bpy is not None:
    build_action()
