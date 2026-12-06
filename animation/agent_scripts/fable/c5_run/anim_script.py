# Knuckle-run cycle for the brute gorilla: diagonal (trot-like) run, hands lead their diagonal foot slightly,
# short flight phase.  All poses are computed analytically (own FK / two-bone IK) and written as keyframes on
# every frame, so nothing needs baking and no constraints are left behind.
import math

N = 14                    # cycle length in frames (frames 1..N loop, frame 1+N == frame 1)
FPS = 24.0
BETA = 0.38               # duty factor of every limb
STEP = 0.72               # stance length (m)
SPEED = STEP / (BETA * N / FPS)   # stride speed so that planted feet do not slide
STRIDE = STEP / BETA      # ground covered per cycle
PI = math.pi
RAD = PI / 180.0


# ----------------------------------------------------------------------------- tiny vector / matrix helpers
def vadd(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def vsub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def vmul(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def vlen(a): return math.sqrt(dot(a, a))
def vnorm(a):
    l = vlen(a)
    return (a[0] / l, a[1] / l, a[2] / l)
def mmul(A, B): return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)) for i in range(3))
def mvec(A, v): return tuple(A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2] for i in range(3))
def mT(A): return tuple(tuple(A[j][i] for j in range(3)) for i in range(3))
IDENT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
def rx(a):
    c, s = math.cos(a), math.sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))
def ry(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))
def rz(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))
def frame(s, d):
    """Orthonormal frame with columns [side, dir, side x dir]."""
    d = vnorm(d)
    s = vnorm(vsub(s, vmul(d, dot(s, d))))
    z = cross(s, d)
    return ((s[0], d[0], z[0]), (s[1], d[1], z[1]), (s[2], d[2], z[2]))
def m2q(m):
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
    l = math.sqrt(sum(c * c for c in q))
    q = tuple(c / l for c in q)
    return q if q[0] >= 0.0 else tuple(-c for c in q)
def q2m(q):
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))
def half_rot(m):
    """Rotation half-way between identity and m."""
    q = m2q(m)
    h = (q[0] + 1.0, q[1], q[2], q[3])
    l = math.sqrt(sum(c * c for c in h))
    return q2m(tuple(c / l for c in h))


# ----------------------------------------------------------------------------- curve helpers
def smooth(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3.0 - 2.0 * t)
def smoother(t):
    t = min(1.0, max(0.0, t))
    return t * t * t * (t * (6.0 * t - 15.0) + 10.0)
def wave(phi, peak, harm=1):
    """Cosine of the cycle with its maximum at phase `peak` (harm = cycles per gait cycle)."""
    return math.cos(2.0 * PI * harm * (phi - peak))
def pchip(keys, x):
    """Periodic (period 1) shape-preserving cubic through keys [(phase, value), ...] sorted by phase."""
    n = len(keys)
    x = x % 1.0
    ext = [(keys[(i % n)][0] + (i // n), keys[i % n][1]) for i in range(-2, n + 2)]
    def tangent(i):
        h0 = ext[i][0] - ext[i - 1][0]; h1 = ext[i + 1][0] - ext[i][0]
        d0 = (ext[i][1] - ext[i - 1][1]) / h0; d1 = (ext[i + 1][1] - ext[i][1]) / h1
        if d0 * d1 <= 0.0:
            return 0.0
        w1 = 2.0 * h1 + h0; w2 = h1 + 2.0 * h0
        return (w1 + w2) / (w1 / d0 + w2 / d1)
    for i in range(1, len(ext) - 2):
        x0, x1 = ext[i][0], ext[i + 1][0]
        if x0 <= x <= x1:
            h = x1 - x0
            t = (x - x0) / h
            m0, m1 = tangent(i), tangent(i + 1)
            h00 = (1 + 2 * t) * (1 - t) ** 2; h10 = t * (1 - t) ** 2
            h01 = t * t * (3 - 2 * t); h11 = t * t * (t - 1)
            return h00 * ext[i][1] + h10 * h * m0 + h01 * ext[i + 1][1] + h11 * h * m1
    return keys[0][1]


# ----------------------------------------------------------------------------- gait definition
LEAD = 0.02   # hands touch down this fraction of the cycle before their diagonal foot
LIMBS = {
    'LL': dict(b=('thigh.L', 'shin.L', 'foot.L', 'toe.L'), sx=1.0, td=0.0, kind='leg'),
    'LR': dict(b=('thigh.R', 'shin.R', 'foot.R', 'toe.R'), sx=-1.0, td=0.5, kind='leg'),
    'HR': dict(b=('upper_arm.R', 'forearm.R', 'hand.R', 'fingers.R'), sx=-1.0, td=1.0 - LEAD, kind='arm'),
    'HL': dict(b=('upper_arm.L', 'forearm.L', 'hand.L', 'fingers.L'), sx=1.0, td=0.5 - LEAD, kind='arm'),
}
KIND = {
    # yc: centre (armature Y) of the stance path of the contact joint (ball of foot / knuckle joint)
    # xc: lateral distance of that joint from the midline, lift: swing height, zoff: height offset on the ground
    'leg': dict(beta=BETA, yc=0.40, xc=0.46, lift=0.19, zoff=0.0, kexp=1.0, a=0.10, b=0.04, xswing=0.03,
                pole=(0.30, -1.0, 0.0),
                # off: pitch (deg, + = heel / wrist up) reached at lift-off, peel: stance fraction where it starts,
                # pk: extra fold in the swing, follow: how the toes / fingers trail the foot / hand
                off=30.0, peel=0.55, pk=38.0, follow=(0.22, 0.70, 0.5)),
    'arm': dict(beta=0.30, yc=-0.51, xc=0.22, lift=0.21, zoff=0.002, kexp=1.0, a=0.10, b=0.04, xswing=0.02,
                pole=(0.45, 1.0, 0.15),
                off=0.0, peel=0.90, pk=44.0, follow=(0.22, 0.70, 0.6)),
}


def limb_targets(limb, rest, phi):
    """Contact-joint position, absolute pitch of the foot/hand bone and of the toe/fingers bone."""
    k = KIND[limb['kind']]
    psi = (phi - limb['td']) % 1.0
    c_rest = rest[limb['b'][3]]['head']
    z0 = c_rest[2] + k['zoff']
    x0 = limb['sx'] * k['xc']
    beta = k['beta']                      # this limb's duty factor; its stance length follows from the speed
    step = STEP * beta / BETA
    if psi < beta:
        u = psi / beta
        y = k['yc'] - step / 2.0 + step * u
        pitch = k['off'] * smooth((u - k['peel']) / (1.0 - k['peel'])) * RAD   # heel peels off, toes stay planted
        return (x0, y, z0), pitch, 0.0, True
    s = (psi - beta) / (1.0 - beta)
    # swing: the lift-off pitch fades out while a smooth bump (peak at 1/3 of the swing) folds the foot / wrist
    pitch = (k['off'] * (1.0 - smooth(s / 0.5)) + k['pk'] * s * s * (1.0 - s) ** 4 / 0.0219479) * RAD
    p = smoother((s - k['a']) / (1.0 - k['a'] - k['b']))
    y = k['yc'] + step / 2.0 + STRIDE * (psi - beta) - STRIDE * p
    z = z0 + k['lift'] * math.sin(PI * s ** k['kexp']) ** 2
    x = x0 + limb['sx'] * k['xswing'] * math.sin(PI * s) ** 2
    f0, f1, fmax = k['follow']
    tip = pitch * fmax * smooth((s - f0) / (f1 - f0))
    return (x, y, z), pitch, tip, False


def solve_pose(rest, phi):
    """Returns {bone: (A, head)}: A = armature-space rotation applied to the rest orientation, head position."""
    pose = {}
    H = lambda n: rest[n]['head']

    def child(name, parent, D):
        Ap, hp = pose[parent]
        pose[name] = (mmul(Ap, D), vadd(hp, mvec(Ap, vsub(H(name), H(parent)))))

    # ---- trunk
    bob = 0.026 * wave(phi, 0.41, 2)                 # highest in the middle of each flight
    root_z = -0.125 + bob
    root_x = 0.0 * wave(phi, 0.17)                 # tiny sway towards the supporting hind foot
    root_y = 0.0 * wave(phi, 0.30, 2)              # surge: slowest after impact, fastest at push-off
    yaw_r = -5.0 * RAD * wave(phi, 0.97)             # hip of the reaching leg goes forward
    roll_r = -2.5 * RAD * wave(phi, 0.20)            # pelvis drops on the swing side
    pitch_r = (-0.5 + 1.3 * wave(phi, 0.10, 2)) * RAD
    A_root = mmul(rz(yaw_r), mmul(ry(roll_r), rx(pitch_r)))
    pose['root'] = (A_root, vadd(H('root'), (root_x, root_y, root_z)))

    yaw_c = 4.5 * RAD * wave(phi, 0.92)              # shoulder of the reaching arm goes forward
    roll_c = 2.2 * RAD * wave(phi, 0.14)
    flex = 2.4 * RAD * wave(phi, 0.17, 2)            # spine rounds under load, opens in flight
    D_sp = mmul(rz((yaw_c - yaw_r) / 4.0), mmul(ry((roll_c - roll_r) / 4.0), rx(flex / 4.0)))
    prev = 'root'
    for n in ('spine_1', 'spine_2', 'spine_3', 'spine_4'):
        child(n, prev, D_sp)
        prev = n
    A_ch = pose['spine_4'][0]
    A_head = mmul(rz(0.25 * yaw_c), rx((1.0 + 2.2 * wave(phi, 0.24, 2)) * RAD))
    child('neck', 'spine_4', half_rot(mmul(mT(A_ch), A_head)))
    pose['head'] = (A_head, vadd(pose['neck'][1], mvec(pose['neck'][0], vsub(H('head'), H('neck')))))

    # ---- shoulders
    for side, sx, hand in (('L', 1.0, 'HL'), ('R', -1.0, 'HR')):
        td = LIMBS[hand]['td']
        prot = -sx * 6.0 * RAD * wave(phi, td - 0.04)
        shrug = -sx * 3.0 * RAD * wave(phi, td + 0.5 * KIND['arm']['beta'])
        child('clavicle.' + side, 'spine_4', mmul(rz(prot), ry(shrug)))

    # ---- limbs (two-bone IK towards the wrist / ankle)
    diag = {}
    for key, limb in LIMBS.items():
        b1, b2, b3, b4 = limb['b']
        k = KIND[limb['kind']]
        par = rest[b1]['parent']
        Ap, hp = pose[par]
        p0 = vadd(hp, mvec(Ap, vsub(H(b1), H(par))))
        c, pitch, tip, planted = limb_targets(limb, rest, phi)
        A3 = rx(pitch)
        A4 = rx(tip)
        target = vadd(c, mvec(A3, vsub(H(b3), H(b4))))
        l1 = vlen(vsub(H(b2), H(b1))); l2 = vlen(vsub(H(b3), H(b2)))
        u1 = vnorm(vsub(H(b2), H(b1))); u2 = vnorm(vsub(H(b3), H(b2)))
        t = vsub(target, p0)
        d = vlen(t)
        diag[key] = dict(reach=d / (l1 + l2), planted=planted)
        that = vmul(t, 1.0 / d)
        d = min(d, (l1 + l2) * 0.9995)
        pole = (limb['sx'] * k['pole'][0], k['pole'][1], k['pole'][2])
        m = vnorm(vsub(pole, vmul(that, dot(pole, that))))
        a = (l1 * l1 - l2 * l2 + d * d) / (2.0 * d)
        h = math.sqrt(max(l1 * l1 - a * a, 0.0))
        p1 = vadd(p0, vadd(vmul(that, a), vmul(m, h)))
        p2 = vadd(p0, vmul(that, d))
        s = cross(m, that)
        if s[0] < 0.0:
            s = vmul(s, -1.0)
        X = (1.0, 0.0, 0.0)
        A1 = mmul(frame(s, vsub(p1, p0)), mT(frame(X, u1)))
        A2 = mmul(frame(s, vsub(p2, p1)), mT(frame(X, u2)))
        pose[b1] = (A1, p0)
        pose[b2] = (A2, p1)
        pose[b3] = (A3, p2)
        pose[b4] = (A4, vadd(p2, mvec(A3, vsub(H(b4), H(b3)))))
    return pose, diag


def local_channels(rest, pose):
    """Pose-bone channels: {bone: (quaternion wxyz, location or None)}."""
    out = {}
    for n, r in rest.items():
        A, h = pose[n]
        R = r['R']
        par = r['parent']
        if par is None:
            D = A
            loc = mvec(mT(R), vsub(h, r['head']))
        else:
            D = mmul(mT(pose[par][0]), A)
            loc = None
        out[n] = (m2q(mmul(mT(R), mmul(D, R))), loc)
    return out


def build_frames(rest):
    frames = []
    for i in range(N):
        pose, _ = solve_pose(rest, i / float(N))
        frames.append(local_channels(rest, pose))
    for n in rest:                                    # keep quaternions on one hemisphere through the loop
        for i in range(1, N):
            q0, q1 = frames[i - 1][n][0], frames[i][n][0]
            if sum(a * b for a, b in zip(q0, q1)) < 0.0:
                frames[i][n] = (tuple(-c for c in q1), frames[i][n][1])
    frames.append(frames[0])                          # frame 1+N is exactly frame 1
    return frames


# ----------------------------------------------------------------------------- Blender side
try:
    import bpy
except ImportError:
    bpy = None

if bpy is not None:
    rig = bpy.data.objects['rig']
    rest = {}
    for b in rig.data.bones:
        ml = b.matrix_local
        rest[b.name] = dict(parent=b.parent.name if b.parent else None,
                            head=tuple(b.head_local), tail=tuple(b.tail_local),
                            R=tuple(tuple(ml[i][j] for j in range(3)) for i in range(3)))
    frames = build_frames(rest)

    scene = bpy.context.scene
    scene.render.fps = 24
    scene.render.fps_base = 1.0
    scene.frame_start = 1
    scene.frame_end = N

    old = bpy.data.actions.get('run')
    if old is not None:
        bpy.data.actions.remove(old)
    action = bpy.data.actions.new('run')
    action.use_fake_user = True
    if rig.animation_data is None:
        rig.animation_data_create()
    rig.animation_data.action = action

    def curve(path, index, group, values):
        fc = action.fcurves.new(data_path=path, index=index, action_group=group)
        fc.keyframe_points.add(len(values))
        for i, v in enumerate(values):
            kp = fc.keyframe_points[i]
            kp.co = (1.0 + i, v)
            kp.interpolation = 'LINEAR'
        fc.update()

    for pb in rig.pose.bones:
        n = pb.name
        pb.rotation_mode = 'QUATERNION'
        pb.location = (0.0, 0.0, 0.0)
        pb.scale = (1.0, 1.0, 1.0)
        base = 'pose.bones["%s"].' % n
        for c in range(4):
            curve(base + 'rotation_quaternion', c, n, [f[n][0][c] for f in frames])
        if frames[0][n][1] is not None:
            for c in range(3):
                curve(base + 'location', c, n, [f[n][1][c] for f in frames])

    action.use_frame_range = True
    action.frame_start = 1
    action.frame_end = 1 + N
    action.use_cyclic = True
    action["speed_mps"] = float(SPEED)
    scene.frame_set(1)
    print('run: %d frames, speed %.3f m/s, stride %.2f m' % (N, SPEED, STRIDE))
