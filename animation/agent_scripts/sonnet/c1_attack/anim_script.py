import bpy
import math
from mathutils import Vector, Matrix, Quaternion

# ---------------------------------------------------------------- setup
N = 40                      # frames 1..1+N, pose(1+N) == pose(1)
rig = bpy.data.objects['rig']
arm = rig.data
IDENT = Matrix.Identity(4)

REST = {b.name: b.matrix_local.copy() for b in arm.bones}
PAR = {b.name: (b.parent.name if b.parent else None) for b in arm.bones}
TAILL = {b.name: b.tail_local.copy() for b in arm.bones}

# parent-first ordering
ORDER = []
_seen = set()
def _visit(n):
    if n in _seen:
        return
    if PAR[n]:
        _visit(PAR[n])
    _seen.add(n)
    ORDER.append(n)
for _b in arm.bones:
    _visit(_b.name)


# ---------------------------------------------------------------- curves (cardinal spline through keys, zero end slope)
def curve(keys, t):
    ts = [k[0] for k in keys]
    vs = [k[1] for k in keys]
    if t <= ts[0]:
        return vs[0]
    if t >= ts[-1]:
        return vs[-1]
    i = 0
    while ts[i + 1] < t:
        i += 1
    def m(j):
        if j == 0 or j == len(ts) - 1:
            return 0.0
        return (vs[j + 1] - vs[j - 1]) / (ts[j + 1] - ts[j - 1])
    h = ts[i + 1] - ts[i]
    s = (t - ts[i]) / h
    h00 = 2 * s ** 3 - 3 * s ** 2 + 1
    h10 = s ** 3 - 2 * s ** 2 + s
    h01 = -2 * s ** 3 + 3 * s ** 2
    h11 = s ** 3 - s ** 2
    return h00 * vs[i] + h10 * h * m(i) + h01 * vs[i + 1] + h11 * h * m(i + 1)


K_PITCH = [(0, 0), (4, -4), (12, 22), (15, 26), (20, -10), (23, -9), (29, -3), (34, 1.5), (40, 0)]
K_FWD = [(0, 0), (4, 0.01), (12, -0.05), (15, -0.07), (20, 0.11), (23, 0.10), (27, 0.04), (32, 0.0), (36, -0.004), (40, 0)]
K_DZ = [(0, 0), (4, -0.035), (12, -0.04), (15, -0.05), (20, -0.10), (23, -0.09), (29, -0.03), (34, 0.0), (40, 0)]
K_YAW = [(0, 0), (12, 4), (15, 5), (20, -4), (23, -3), (29, -1), (34, 0.5), (40, 0)]
K_NECK = [(0, 0), (4, 2), (12, 10), (15, 12), (20, -12), (23, -10), (29, -4), (34, 2), (40, 0)]
K_HEAD = [(0, 0), (4, 3), (12, 15), (15, 18), (20, -16), (23, -13), (29, -5), (34, 3), (40, 0)]
K_MAND = [(0, 0), (4, 2), (12, 34), (15, 40), (20, -4), (23, 6), (29, 4), (34, 0), (40, 0)]
K_ANT = [(0, 0), (12, -18), (15, -22), (20, 16), (23, 6), (26, -3), (31, 0), (40, 0), (50, 0)]
K_ABD = [(0, 0), (12, -8), (15, -10), (20, 12), (23, 5), (26, -3), (31, 0), (40, 0), (50, 0)]
def ss(a, b, t):
    x = min(1.0, max(0.0, (t - a) / (b - a)))
    return x * x * x * (x * (6 * x - 15) + 10)


PIVOT = Vector((0.0, -0.03, 0.80))
AX = Vector((1, 0, 0))
AY = Vector((0, 1, 0))
AZ = Vector((0, 0, 1))


def Rx(a):
    return Matrix.Rotation(a, 3, 'X')


def body_matrix(f):
    th = math.radians(curve(K_PITCH, f))
    yaw = math.radians(curve(K_YAW, f))
    fwd = curve(K_FWD, f)
    dz = curve(K_DZ, f) - 0.02
    R = (Matrix.Rotation(yaw, 4, 'Z') @ Matrix.Rotation(-th, 4, 'X'))
    G = Matrix.Translation(PIVOT) @ R @ Matrix.Translation(-PIVOT)
    return Matrix.Translation(Vector((0, -fwd, dz))) @ G


# ---------------------------------------------------------------- legs
LEGS = []
for side in ('L', 'R'):
    for pos in ('front', 'mid', 'back'):
        LEGS.append(dict(
            side=side, pos=pos,
            cx='coxa_%s.%s' % (pos, side), fm='femur_%s.%s' % (pos, side),
            tb='tibia_%s.%s' % (pos, side), ts='tarsus_%s.%s' % (pos, side),
            ft='foot_%s.%s' % (pos, side), to='toe_%s.%s' % (pos, side)))
for lg in LEGS:
    A0 = REST[lg['fm']].translation.copy()
    B0 = REST[lg['tb']].translation.copy()
    C0 = REST[lg['ts']].translation.copy()
    T0 = Vector(TAILL[lg['to']])
    lg.update(A0=A0, B0=B0, C0=C0, T0=T0, L1=(B0 - A0).length, L2=(C0 - B0).length)
    v = (C0 - A0).normalized()
    w = B0 - A0
    lg['n_rest'] = (w - v * w.dot(v)).normalized()


def quat_to_basis(q):
    return q.to_matrix().to_4x4()


def solve_frame(f):
    poses, basis = {}, {}

    def carried(n):
        p = PAR[n]
        if p is None:
            return REST[n].copy()
        return poses[p] @ REST[p].inverted() @ REST[n]

    def setb(n, B):
        basis[n] = B
        poses[n] = carried(n) @ B

    def rot_rest_axis(n, axis, ang):
        la = (REST[n].to_3x3().inverted() @ axis).normalized()
        return Quaternion(la, ang).to_matrix().to_4x4()

    G = body_matrix(f)
    neck_v = curve(K_NECK, f)
    head_v = curve(K_HEAD, f)
    mand_v = math.radians(curve(K_MAND, f))
    ant_f = lambda k: curve(K_ANT, f - 1.2 * k)
    abd_f = lambda k: curve(K_ABD, f - 1.5 * k)
    legnames = set()
    for lg in LEGS:
        legnames.update([lg['cx'], lg['fm'], lg['tb'], lg['ts'], lg['ft'], lg['to']])

    for n in ORDER:
        if n in legnames:
            continue
        B = IDENT.copy()
        if n == 'thorax':
            B = REST[n].inverted() @ G @ REST[n]
        elif n == 'prothorax':
            B = rot_rest_axis(n, AX, -math.radians(0.3 * neck_v))
        elif n == 'neck':
            B = rot_rest_axis(n, AX, -math.radians(neck_v))
        elif n == 'head':
            B = rot_rest_axis(n, AX, -math.radians(head_v))
        elif n.startswith('mandible_1'):
            sgn = -1 if n.endswith('.L') else 1
            B = rot_rest_axis(n, AY, sgn * mand_v)
        elif n.startswith('mandible_2'):
            sgn = -1 if n.endswith('.L') else 1
            B = rot_rest_axis(n, AY, sgn * 0.5 * mand_v)
        elif n.startswith('antenna_'):
            k = int(n.split('_')[1].split('.')[0])
            B = rot_rest_axis(n, AX, math.radians(0.45 * ant_f(k)))
        elif n.startswith('abdomen_'):
            k = int(n.split('_')[1])
            B = rot_rest_axis(n, AX, math.radians(0.35 * abd_f(k)))
        setb(n, B)
        # legs hang off these bones; solve them as soon as their parent exists
        for lg in LEGS:
            if PAR[lg['cx']] == n:
                solve_leg(lg, f, carried, setb, poses)
    return poses, basis


STATS = {'clamp': 0, 'maxerr': 0.0}


def solve_leg(lg, f, carried, setb, poses):
    cx, fm, tb, ts = lg['cx'], lg['fm'], lg['tb'], lg['ts']
    setb(cx, IDENT.copy())
    Rcarry = (poses[cx] @ REST[cx].inverted()).to_3x3()
    Cf = carried(fm)
    A = Cf.translation.copy()
    L1, L2 = lg['L1'], lg['L2']
    C0, T0 = lg['C0'], lg['T0']
    foot_off = T0 - C0
    Rs_rest = REST[ts].to_3x3()

    Rinv = Rs_rest.inverted()
    maxd = 0.96 * (L1 + L2)
    mind = abs(L1 - L2) + 0.05

    def C_of(T, phi):
        return T - Rx(phi) @ foot_off

    def find_phi(T, phi0):
        # smallest tarsus tilt (about world X) around phi0 that keeps the toe on T within leg reach
        def ok(p):
            return mind <= (C_of(T, p) - A).length <= maxd
        if ok(phi0):
            return phi0
        s0 = 1.0 if (C_of(T, phi0 + 0.09) - A).length < (C_of(T, phi0 - 0.09) - A).length else -1.0
        for k in range(1, 400):
            for sg in (s0, -s0):
                p = phi0 + sg * math.radians(0.25 * k)
                if ok(p):
                    return p
        return phi0

    phi = find_phi(T0, 0.0)
    Q_C = (Rx(phi) @ Rs_rest).to_quaternion()
    T = T0.copy()
    Q = Q_C
    if lg['pos'] == 'front':
        xs = 1.0 if lg['side'] == 'L' else -1.0
        T_B = Vector((0.26 * xs, -0.70 if xs > 0 else -0.74, T0.z + 0.01))
        def toe_A():
            c_rel = (C0 - lg['A0']) + Vector((0.06 * xs, -0.04, 0.15))
            Qa = (Rcarry @ Rx(math.radians(-50)) @ Rs_rest).to_quaternion()
            Ta = A + Rcarry @ c_rel + (Qa.to_matrix() @ Rinv) @ foot_off
            return Ta, Qa
        def toe_B():
            pb = find_phi(T_B, math.radians(-45))
            return T_B, (Rx(pb) @ Rs_rest).to_quaternion()
        if f < 15:
            Ta, Qa = toe_A()
            wh, wv = ss(4, 12, f), ss(1, 9, f)
            T = Vector((T0.x + (Ta.x - T0.x) * wh, T0.y + (Ta.y - T0.y) * wh, T0.z + (Ta.z - T0.z) * wv))
            Q = Q_C.slerp(Qa, wh)
        elif f < 20:
            Ta, Qa = toe_A()
            Tb, Qb = toe_B()
            u = (f - 15) / 5.0
            e = ss(0, 1, u)
            T = Ta.lerp(Tb, e)
            Q = Qa.slerp(Qb, e)
        else:
            Tb, Qb = toe_B()
            wxy = ss(30, 35, f)
            lift = ss(27, 31, f) * (1 - ss(34, 38, f))
            T = Vector((Tb.x + (T0.x - Tb.x) * wxy, Tb.y + (T0.y - Tb.y) * wxy, T0.z + 0.01 * (1 - wxy) + 0.17 * lift))
            Q = Qb.slerp(Q_C, ss(28, 35, f))
    C = T - (Q.to_matrix() @ Rinv) @ foot_off

    vec = C - A
    d = vec.length
    dd = min(max(d, mind), maxd + 0.01)
    if abs(dd - d) > 1e-6:
        STATS['clamp'] += 1
        if STATS['clamp'] <= 14:
            print('DIAG clamp', lg['cx'], 'f', f, 'd', round(d, 3), '->', round(dd, 3), 'phi', round(math.degrees(phi), 1), 'T', tuple(round(v, 2) for v in T))
        STATS['maxerr'] = max(STATS['maxerr'], abs(dd - d))
        C = A + vec.normalized() * dd
        d = dd

    u = (C - A) / d
    nn = Rcarry @ lg['n_rest']
    nn = (nn - u * nn.dot(u)).normalized()
    a = (L1 ** 2 - L2 ** 2 + d ** 2) / (2 * d)
    h = math.sqrt(max(L1 ** 2 - a ** 2, 1e-9))
    B = A + u * a + nn * h

    # femur
    Rf_c = Cf.to_3x3()
    q = (Rf_c @ AY).rotation_difference((B - A).normalized())
    Df = q.to_matrix().to_4x4() @ Cf.to_3x3().to_4x4()
    Df.translation = A
    setb(fm, Cf.inverted() @ Df)
    # tibia
    Ct = carried(tb)
    q = (Ct.to_3x3() @ AY).rotation_difference((C - B).normalized())
    Dt = q.to_matrix().to_4x4() @ Ct.to_3x3().to_4x4()
    Dt.translation = B
    setb(tb, Ct.inverted() @ Dt)
    # tarsus (foot and toe ride rigidly on it)
    Cs = carried(ts)
    Ds = Q.to_matrix().to_4x4()
    Ds.translation = C
    setb(ts, Cs.inverted() @ Ds)
    setb(lg['ft'], IDENT.copy())
    setb(lg['to'], IDENT.copy())


# ---------------------------------------------------------------- bake into an action
act = bpy.data.actions.new('attack')
if rig.animation_data is None:
    rig.animation_data_create()
rig.animation_data.action = act

frames = {}
for f in range(N):
    frames[f] = solve_frame(float(f))
frames[N] = frames[0]

prev_q = {}
chan = {}
for f in range(N + 1):
    poses, basis = frames[f]
    for n, B in basis.items():
        q = B.to_quaternion()
        if n in prev_q and q.dot(prev_q[n]) < 0:
            q.negate()
        prev_q[n] = q
        chan.setdefault(n, []).append((q.copy(), B.translation.copy()))

for n, lst in chan.items():
    grp = act.groups.new(n)
    dp = 'pose.bones["%s"].' % n
    comps = [('rotation_quaternion', 4, lambda e, i: e[0][i])]
    if n == 'thorax':
        comps.append(('location', 3, lambda e, i: e[1][i]))
    for prop, cnt, getter in comps:
        for i in range(cnt):
            fc = act.fcurves.new(data_path=dp + prop, index=i, action_group=n)
            fc.keyframe_points.add(len(lst))
            for k, e in enumerate(lst):
                kp = fc.keyframe_points[k]
                kp.co = (1 + k, getter(e, i))
                kp.interpolation = 'LINEAR'
            fc.update()

act.use_frame_range = True
act.frame_start = 1
act.frame_end = 1 + N
act['speed_mps'] = 0.0
sc = bpy.context.scene
sc.frame_start = 1
sc.frame_end = 1 + N
sc.render.fps = 24

# ---------------------------------------------------------------- diagnostics (own FK)
def tail_pos(poses, n):
    return poses[n] @ (REST[n].inverted() @ Vector(TAILL[n]))

minz = {}
for f in range(N + 1):
    poses, _ = frames[f]
    for n in ('toe_front.L', 'toe_front.R', 'toe_mid.L', 'toe_mid.R', 'toe_back.L', 'toe_back.R',
              'mandible_2.L', 'mandible_2.R', 'head', 'abdomen_4'):
        z = tail_pos(poses, n).z
        minz[n] = min(minz.get(n, 9), z)
print('DIAG clamp events', STATS['clamp'], 'max clamp err', round(STATS['maxerr'], 4))
print('DIAG min z', {k: round(v, 3) for k, v in minz.items()})
for n in ('toe_front.L', 'toe_mid.L', 'toe_back.L', 'toe_back.R'):
    p0 = tail_pos(frames[0][0], n)
    dev = max((tail_pos(frames[f][0], n) - p0).length for f in range(N + 1))
    print('DIAG toe max dist from start', n, round(dev, 3))

# pop diagnostic: deviation of each bone tail from the midpoint of its neighbours
names = [n for n in ORDER]
devs = {}
for f in range(1, N):
    worst = (0, None)
    for n in names:
        p0, p1, p2 = (tail_pos(frames[k][0], n) for k in (f - 1, f, f + 1))
        d = (p1 - (p0 + p2) * 0.5).length
        if d > worst[0]:
            worst = (d, n)
    devs[f] = worst
print('DIAG pops(frame1-based: maxdev cm bone)', [(f + 1, round(w[0] * 100, 1), w[1]) for f, w in devs.items() if w[0] > 0.02])
