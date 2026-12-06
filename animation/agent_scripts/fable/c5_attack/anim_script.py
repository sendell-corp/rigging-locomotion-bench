"""attack -- brute gorilla: rear up on the hind legs, both fists cocked overhead, slam them into the
ground in front, absorb the impact, then walk the knuckles back into the start stance.

Run as:  blender -b rig.blend -P anim_script.py

The pose of every frame is solved here in plain Python (pelvis/spine FK, analytic two-bone IK for
legs and arms) and written as one key per frame on the pose bones, so nothing needs baking and no
constraints or helper objects are left behind.
"""
import math
import os
import json

try:
    import bpy
except ImportError:  # the solver also runs outside Blender (offline preview / checks)
    bpy = None

ACTION = "attack"
FPS = 24
N = 66                       # loop length: frames 1..N, frame 1+N == frame 1
REACH = 0.20                 # how far ahead of the rest knuckle spots the fists land (m)
STEP_H = 0.16                # knuckle lift when the hands walk back (m)
PEEL_H = 0.12                # straight-up lift of the knuckles before the arms swing (m)
LEG_MAX = 0.9985             # max leg / arm extension (fraction of thigh+shin, upper+fore)
ARM_MAX = 0.9990

# key frames of the performance
F_DIP = 7                    # bottom of the gather
F_OFF0, F_OFF1 = 10, 15      # knuckles peel off the ground
F_TOP = 28                   # reared up
F_GO = 32                    # strike starts
F_HIT = 40                   # fists hit the ground
F_SQ = 43                    # deepest compression
F_UP = 50                    # start of the walk back
STEP_R = (50, 57)            # right knuckle steps back
STEP_L = (56, 63)            # left knuckle steps back
F_REST = 64                  # back in the start stance
F_END = 1 + N


# ----------------------------------------------------------------------------- small linear algebra
def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mul(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def length(a):
    return math.sqrt(dot(a, a))


def norm(a):
    l = length(a)
    return (a[0] / l, a[1] / l, a[2] / l) if l > 1e-12 else (0.0, 0.0, 0.0)


def lerp(a, b, t):
    return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t)


def perp(v, axis):
    """unit component of v perpendicular to the unit vector axis"""
    return norm(sub(v, mul(axis, dot(v, axis))))


IDENT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def mm(a, b):
    return tuple(tuple(a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] for j in range(3)) for i in range(3))


def mv(a, v):
    return (a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
            a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
            a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2])


def mt(a):
    return tuple(tuple(a[j][i] for j in range(3)) for i in range(3))


def cols(x, y, z):
    return ((x[0], y[0], z[0]), (x[1], y[1], z[1]), (x[2], y[2], z[2]))


def rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def rot_axis(k, deg):
    k = norm(k)
    s, c = math.sin(math.radians(deg)), math.cos(math.radians(deg))
    K = ((0.0, -k[2], k[1]), (k[2], 0.0, -k[0]), (-k[1], k[0], 0.0))
    KK = mm(K, K)
    return tuple(tuple(IDENT[i][j] + s * K[i][j] + (1.0 - c) * KK[i][j] for j in range(3)) for i in range(3))


def rot_between(u, v):
    """shortest rotation taking direction u onto direction v"""
    u, v = norm(u), norm(v)
    ax = cross(u, v)
    s, c = length(ax), dot(u, v)
    if s < 1e-9:
        return IDENT
    k = norm(ax)
    K = ((0.0, -k[2], k[1]), (k[2], 0.0, -k[0]), (-k[1], k[0], 0.0))
    KK = mm(K, K)
    return tuple(tuple(IDENT[i][j] + s * K[i][j] + (1.0 - c) * KK[i][j] for j in range(3)) for i in range(3))


def m2q(m):
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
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
    return tuple(c / l for c in q)


def q2m(q):
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def mslerp(a, b, t):
    if t <= 0.0:
        return a
    if t >= 1.0:
        return b
    qa, qb = m2q(a), m2q(b)
    d = sum(p * q for p, q in zip(qa, qb))
    if d < 0.0:
        qb, d = tuple(-c for c in qb), -d
    if d > 0.9995:
        q = tuple(p + (q_ - p) * t for p, q_ in zip(qa, qb))
    else:
        th = math.acos(d)
        s0, s1 = math.sin((1 - t) * th) / math.sin(th), math.sin(t * th) / math.sin(th)
        q = tuple(p * s0 + q_ * s1 for p, q_ in zip(qa, qb))
    l = math.sqrt(sum(c * c for c in q))
    return q2m(tuple(c / l for c in q))


# ----------------------------------------------------------------------------- animation curves
class Track:
    """Keys (frame, value[, mode]). Default segments are auto-clamped cubic (like auto-clamped bezier
    handles); mode on a key shapes the segment arriving at it: ('in', p) accelerates into the key,
    ('out', p) leaves fast and settles, 'lin', 'smooth'."""

    def __init__(self, *keys):
        self.k = [(float(k[0]), float(k[1]), k[2] if len(k) > 2 else None) for k in keys]
        n = len(self.k)
        self.m = [0.0] * n
        for i in range(1, n - 1):
            f0, v0, _ = self.k[i - 1]
            f1, v1, _ = self.k[i]
            f2, v2, _ = self.k[i + 1]
            s0, s1 = (v1 - v0) / (f1 - f0), (v2 - v1) / (f2 - f1)
            if s0 * s1 > 0.0:
                t = (v2 - v0) / (f2 - f0)
                lim = 3.0 * min(abs(s0), abs(s1))
                self.m[i] = math.copysign(min(abs(t), lim), t)

    def __call__(self, f):
        k = self.k
        if f <= k[0][0]:
            return k[0][1]
        if f >= k[-1][0]:
            return k[-1][1]
        for i in range(len(k) - 1):
            f0, v0, _ = k[i]
            f1, v1, md = k[i + 1]
            if f0 <= f <= f1:
                T = f1 - f0
                u = (f - f0) / T
                if md is None:
                    m0, m1 = self.m[i] * T, self.m[i + 1] * T
                    u2, u3 = u * u, u * u * u
                    return ((2 * u3 - 3 * u2 + 1) * v0 + (u3 - 2 * u2 + u) * m0
                            + (-2 * u3 + 3 * u2) * v1 + (u3 - u2) * m1)
                kind, p = md if isinstance(md, tuple) else (md, 2.0)
                if kind == 'in':
                    u = u ** p
                elif kind == 'out':
                    u = 1.0 - (1.0 - u) ** p
                elif kind == 'smooth':
                    u = u * u * (3.0 - 2.0 * u)
                return v0 + (v1 - v0) * u
        return k[-1][1]


PHI0 = -75.07                # rest arm direction in the chest's sagittal plane (deg above forward)


def build_tracks(rest):
    """all animation curves; the arm curves end the strike exactly on the planted hit pose"""
    tr = {
        # pelvis: pitch-up about the hip axis (deg), hips riding back (+) / forward on the thighs (m)
        # (the torso stops dead on the hit, then sags in softly: no elbow whiplash)
        'pitch': Track((1, 0), (F_DIP, -3), (F_TOP, 11), (F_GO, 12), (F_HIT, -5, ('in', 1.7)),
                       (F_SQ + 2, -9, 'smooth'), (F_UP, -7), (STEP_L[0] + 1, -4.5), (F_REST, 0), (F_END, 0)),
        'hip': Track((1, 0), (F_DIP, 0.04), (F_OFF1, 0.11), (F_TOP, 0.14), (F_GO, 0.14), (F_HIT, -0.05, ('in', 1.6)),
                     (F_SQ + 2, -0.07, 'smooth'), (F_UP, -0.04), (F_REST, 0), (F_END, 0)),
        # spine: extension per spine bone (deg, + arches back), twist / side bend per bone
        'arch': Track((1, 0), (F_DIP, -1.2), (F_TOP, 2.1), (F_GO, 2.5), (F_HIT, -1.5, ('in', 1.7)),
                      (F_SQ + 2, -3.5, 'smooth'), (F_UP, -2.2), (STEP_L[0] + 1, -1.3), (F_REST, 0), (F_END, 0)),
        'twist': Track((1, 0), (F_END, 0)),
        'side': Track((1, 0), (F_END, 0)),
        # neck / head pitch-up relative to the chest (deg)
        'neck': Track((1, 0), (F_DIP, -2), (F_TOP, -8), (F_GO, -5), (F_HIT - 1, 3), (F_HIT + 3, -4),
                      (F_UP, 8), (F_REST, 0), (F_END, 0)),
        'head': Track((1, 0), (F_DIP, -3), (F_TOP, -10), (F_GO, -4), (F_HIT - 1, 4), (F_HIT + 3, -7),
                      (F_UP, 10), (F_REST, 0), (F_END, 0)),
        # arms: plant weight (1 = wrist pinned to its ground goal), shoulder girdle, elbow flare
        'plant': Track((1, 1), (F_OFF0 + 2, 1), (F_OFF0 + 7, 0, 'smooth'), (F_HIT - 1, 0), (F_HIT, 1, 'lin'),
                       (F_END, 1)),
        # same for the hand orientation: lets go later, and turns knuckles-down again on the way into the hit
        'plant_o': Track((1, 1), (F_OFF0 + 3, 1), (F_OFF0 + 10, 0, 'smooth'), (F_HIT - 4, 0),
                         (F_HIT - 1, 1, 'smooth'), (F_END, 1)),
        'elev': Track((1, 0), (F_OFF0, 0), (F_TOP, 3), (F_GO, 4), (F_HIT, 0, ('in', 1.5)), (F_END, 0)),
        'prot': Track((1, 0), (F_OFF0, 0), (F_TOP, -4), (F_GO, -6), (F_HIT, 8, ('in', 1.5)), (F_SQ + 2, 10, 'smooth'), (F_REST, 0),
                      (F_END, 0)),
        'flare': Track((1, 0), (F_OFF0 + 2, 0), (F_OFF0 + 10, 0.8), (F_TOP, 1.3), (F_GO, 1.4), (F_HIT, 0.4),
                       (F_SQ + 2, 0.8, 'smooth'), (F_UP, 0.6), (F_REST, 0), (F_END, 0)),
        'wrist': Track((1, 0), (F_END, 0)),
    }
    ph, ex = PHI0, 0.95
    for it in range(2):
        # free fists: direction phi about the shoulders (deg, chest frame), extension (fraction of full reach)
        tr['phi'] = Track((1, PHI0), (F_OFF0 + 2, PHI0), (F_TOP, 35), (F_GO, 40), (F_HIT, ph, ('in', 1.9)),
                          (F_END, PHI0))
        tr['ext'] = Track((1, 0.998), (F_OFF0 + 2, 0.998), (F_OFF0 + 10, 0.66), (F_TOP, 0.44), (F_GO, 0.41),
                          (F_HIT - 3, 0.62), (F_HIT, ex, ('in', 1.5)), (F_END, 0.998))
        if it == 0:
            v = solve(F_HIT, rest, tr)[2]['armvec']
            ph, ex = math.degrees(math.atan2(v[2], -v[1])), length(v) / sum(rest.arm['L'])
    return tr


def hand_goal(side, f, rest):
    """world position of the planted wrist: rest spot, the hit spot REACH ahead, and the step back"""
    w0 = rest.h['hand.' + side]
    a, b = STEP_L if side == 'L' else STEP_R
    if f <= F_OFF1 + 1:                                  # peel off: straight up first
        g = min(1.0, max(0.0, (f - F_OFF0) / 4.0))
        return add(w0, (0.0, 0.0, PEEL_H * g * g))
    if f <= a:
        return add(w0, (0.0, -REACH, 0.0))
    if f >= b:
        return w0
    u = (f - a) / float(b - a)                           # step back: up, across, set down softly
    g = min(1.0, max(0.0, (u - 0.25) / 0.5))
    g = g * g * (3.0 - 2.0 * g)
    return add(w0, (0.0, -REACH * (1.0 - g), STEP_H * math.sin(math.pi * u) ** 2))


# ----------------------------------------------------------------------------- rest data
SPINE = ['spine_1', 'spine_2', 'spine_3', 'spine_4']
ORDER = ['root'] + SPINE + ['neck', 'head']
for _s in ('L', 'R'):
    ORDER += [b + '.' + _s for b in ('clavicle', 'upper_arm', 'forearm', 'hand', 'fingers')]
for _s in ('L', 'R'):
    ORDER += [b + '.' + _s for b in ('thigh', 'shin', 'foot', 'toe')]


class Rest:
    def __init__(self, bones):
        """bones: name -> dict(parent, head, tail, mat (3x3 rows of the armature-space rest matrix))"""
        self.parent = {n: b['parent'] for n, b in bones.items()}
        self.h = {n: tuple(b['head']) for n, b in bones.items()}
        self.t = {n: tuple(b['tail']) for n, b in bones.items()}
        self.R = {n: tuple(tuple(r) for r in b['mat']) for n, b in bones.items()}
        self.Rt = {n: mt(m) for n, m in self.R.items()}
        hl, hr = self.h['thigh.L'], self.h['thigh.R']
        self.pivot = (0.0, 0.5 * (hl[1] + hr[1]), 0.5 * (hl[2] + hr[2]))
        self.leg = {s: (length(sub(self.h['shin.' + s], self.h['thigh.' + s])),
                        length(sub(self.h['foot.' + s], self.h['shin.' + s]))) for s in 'LR'}
        self.arm = {s: (length(sub(self.h['forearm.' + s], self.h['upper_arm.' + s])),
                        length(sub(self.h['hand.' + s], self.h['forearm.' + s]))) for s in 'LR'}
        self.clav = {s: length(sub(self.h['upper_arm.' + s], self.h['clavicle.' + s])) for s in 'LR'}


def rest_from_blender(rig):
    bones = {}
    for b in rig.data.bones:
        m = b.matrix_local
        bones[b.name] = {'parent': b.parent.name if b.parent else None, 'head': tuple(b.head_local),
                         'tail': tuple(b.tail_local), 'mat': [[m[i][j] for j in range(3)] for i in range(3)]}
    return Rest(bones)


def rest_from_dump(path):
    with open(path) as fh:
        return Rest(json.load(fh)['bones'])


# ----------------------------------------------------------------------------- pose solver
def two_bone(S, T, l1, l2, pole, lim):
    """joint position of a two-bone chain from S towards T, bent towards pole; returns (mid, end, u)"""
    v = sub(T, S)
    d = length(v)
    n = norm(v)
    d = max(min(d, (l1 + l2) * lim), abs(l1 - l2) + 1e-4)
    a = (l1 * l1 - l2 * l2 + d * d) / (2.0 * d)
    h = math.sqrt(max(l1 * l1 - a * a, 0.0))
    u = perp(pole, n)
    return add(S, add(mul(n, a), mul(u, h))), add(S, mul(n, d)), u


def solve(f, rest, tr):
    """armature-space pose of frame f: D[bone] = rotation delta from rest, P[bone] = head position"""
    c = {k: t(f) for k, t in tr.items()}
    D, P = {}, {}
    info = {}

    # pelvis. The heels are skinned to the shins, so shins and feet stay exactly in their rest footprint:
    # the hips may only ride back / forth on the thighs (each hip joint on a sphere about its fixed knee,
    # solved for pelvis height and roll) and the pelvis pitches about the hip-to-hip axis.
    hr = rest.h['root']
    mid0 = rest.pivot

    def hips(tz, roll):
        q = rot_y(roll)
        return q, {s: add(add(mid0, (0.0, c['hip'], tz)), mv(q, sub(rest.h['thigh.' + s], mid0))) for s in 'LR'}

    def resid(tz, roll):
        hh = hips(tz, roll)[1]
        return [length(sub(hh[s], rest.h['shin.' + s])) - rest.leg[s][0] for s in 'LR']

    tz, roll = 0.0, 0.0
    for _ in range(10):
        r0 = resid(tz, roll)
        ra, rb = resid(tz + 1e-4, roll), resid(tz, roll + 1e-2)
        a11, a21 = (ra[0] - r0[0]) / 1e-4, (ra[1] - r0[1]) / 1e-4
        a12, a22 = (rb[0] - r0[0]) / 1e-2, (rb[1] - r0[1]) / 1e-2
        det = a11 * a22 - a12 * a21
        if abs(det) < 1e-12:
            break
        tz -= (a22 * r0[0] - a12 * r0[1]) / det
        roll -= (a11 * r0[1] - a21 * r0[0]) / det
    q_roll, hip = hips(tz, roll)
    Dr = mm(rot_axis(sub(hip['L'], hip['R']), -c['pitch']), q_roll)
    info['root_fix'] = 0.0
    D['root'], P['root'] = Dr, add(add(mid0, (0.0, c['hip'], tz)), mv(Dr, sub(hr, mid0)))

    def child(b, q):
        p = rest.parent[b]
        D[b] = mm(D[p], q)
        P[b] = add(P[p], mv(D[p], sub(rest.h[b], rest.h[p])))

    q_sp = mm(rot_z(c['side']), mm(rot_y(c['twist']), rot_x(-c['arch'])))
    for b in SPINE:
        child(b, q_sp)
    child('neck', rot_x(-c['neck']))
    child('head', rot_x(-c['head']))
    Dc = D['spine_4']

    # arms. In the air the two fists travel as one rigid block (knuckles side by side, exactly as they
    # sit in the rest stance) on an arc about the shoulders: a double-fist hammer.
    sides = (('L', 1.0), ('R', -1.0))
    w = c['plant']
    base = {}
    for s, sg in sides:
        cl = 'clavicle.' + s
        child(cl, mm(rot_y(-sg * c['elev']), rot_z(-sg * c['prot'])))
        base[s] = (D[cl], add(P[cl], mv(D[cl], sub(rest.h['upper_arm.' + s], rest.h[cl]))))
    ph = math.radians(c['phi'])
    smid = lerp(base['L'][1], base['R'][1], 0.5)
    cfree = add(smid, mv(Dc, mul((0.0, -math.cos(ph), math.sin(ph)), sum(rest.arm['L']) * c['ext'])))
    c0 = lerp(rest.h['hand.L'], rest.h['hand.R'], 0.5)
    Dh = Dc
    for it in range(2):
        ride = {}
        for s, sg in sides:
            cl, ua, fa, ha, fi = ('clavicle.' + s, 'upper_arm.' + s, 'forearm.' + s, 'hand.' + s, 'fingers.' + s)
            l1, l2 = rest.arm[s]
            C = P[cl]
            D[cl], S = base[s]
            goal = hand_goal(s, f, rest)
            T = lerp(add(cfree, mv(Dh, sub(rest.h[ha], c0))), goal, w)
            if w > 0.0 and f < F_GO:                       # peeling off: never dips below its planted height
                T = (T[0], T[1], max(T[2], rest.h[ha][2]))
            # a planted hand out of reach: let the shoulder girdle follow it
            r = (l1 + l2) * ARM_MAX
            info['arm_' + s] = length(sub(T, S)) / (l1 + l2)
            info['clav_' + s] = 0.0
            if length(sub(T, S)) > r:
                a = sub(T, C)
                dd, k = length(a), rest.clav[s]
                an = norm(a)
                if dd < k + r:
                    x = (k * k - r * r + dd * dd) / (2.0 * dd)
                    rho = math.sqrt(max(k * k - x * x, 0.0))
                    S2 = add(C, add(mul(an, x), mul(perp(sub(S, C), an), rho)))
                else:
                    S2 = add(C, mul(an, k))
                D[cl] = mm(rot_between(sub(S, C), sub(S2, C)), D[cl])
                info['clav_' + s] = length(sub(S2, S))
                S = S2
            P[ua] = S
            # elbow: bends in the arm's own sagittal plane (rest: straight back), flared outwards on demand
            nc = mv(mt(Dc), norm(sub(T, S)))
            pa = math.atan2(nc[2], -nc[1])
            pole = mv(Dc, (sg * c['flare'], -math.sin(pa), -math.cos(pa)))
            E, W, u = two_bone(S, T, l1, l2, pole, ARM_MAX)
            info['wrist_err_' + s] = length(sub(W, T))
            y = norm(sub(E, S))
            z = perp(u, y)
            D[ua] = mm(cols(cross(y, z), y, z), rest.Rt[ua])
            y = norm(sub(W, E))
            z = perp(u, y)
            D[fa], P[fa] = mm(cols(cross(y, z), y, z), rest.Rt[fa]), E
            P[ha] = W
            ride[s] = mm(mm(mm(D[fa], rest.R[fa]), mm(mm(rest.Rt[fa], rest.R[ha]), rot_x(c['wrist']))), rest.Rt[ha])
        if it == 0:
            Dh = mslerp(ride['L'], ride['R'], 0.5)     # the block follows the forearms
    info['armvec'] = mv(mt(Dc), sub(lerp(P['hand.L'], P['hand.R'], 0.5), smid))
    for s, sg in sides:
        ha, fi = 'hand.' + s, 'fingers.' + s
        # on the ground the hand keeps its rest (knuckles down) orientation
        D[ha] = mslerp(Dh, IDENT, c['plant_o'])
        D[fi], P[fi] = D[ha], add(P[ha], mv(D[ha], sub(rest.h[fi], rest.h[ha])))

    for s, sg in (('L', 1.0), ('R', -1.0)):
        th, sh, fo, to = 'thigh.' + s, 'shin.' + s, 'foot.' + s, 'toe.' + s
        H = add(P['root'], mv(Dr, sub(rest.h[th], hr)))
        leg0 = sub(rest.h[sh], rest.h[th])
        D[th], P[th] = rot_between(leg0, sub(rest.h[sh], H)), H      # thigh swings about the fixed knee
        D[sh], P[sh] = IDENT, add(H, mv(D[th], leg0))
        D[fo], P[fo] = IDENT, add(P[sh], sub(rest.h[fo], rest.h[sh]))
        D[to], P[to] = IDENT, add(P[fo], sub(rest.h[to], rest.h[fo]))
        info['ankle_err_' + s] = length(sub(P[fo], rest.h[fo]))
    return D, P, info


def local_channels(D, P, rest):
    """pose-bone channels: name -> (quaternion wxyz, location or None)"""
    out = {}
    for b in ORDER:
        p = rest.parent[b]
        if p is None:
            basis = mm(rest.Rt[b], mm(D[b], rest.R[b]))
            loc = mv(rest.Rt[b], sub(P[b], rest.h[b]))
        else:
            basis = mm(rest.Rt[b], mm(mt(D[p]), mm(D[b], rest.R[b])))
            loc = None
        out[b] = (m2q(basis), loc)
    return out


def all_frames(rest):
    tr = build_tracks(rest)
    frames = list(range(1, F_END + 1))
    chans = []
    for f in frames:
        D, P, _ = solve(f if f < F_END else 1, rest, tr)
        chans.append(local_channels(D, P, rest))
    # keep quaternion signs continuous
    for b in ORDER:
        prev = None
        for ch in chans:
            q, loc = ch[b]
            if prev is not None and sum(x * y for x, y in zip(q, prev)) < 0.0:
                q = tuple(-x for x in q)
                ch[b] = (q, loc)
            prev = q
    return frames, chans


# ----------------------------------------------------------------------------- Blender side
def build():
    rig = bpy.data.objects['rig']
    rest = rest_from_blender(rig)
    frames, chans = all_frames(rest)

    old = bpy.data.actions.get(ACTION)
    if old is not None:
        bpy.data.actions.remove(old)
    act = bpy.data.actions.new(ACTION)
    act.name = ACTION
    if rig.animation_data is None:
        rig.animation_data_create()
    rig.animation_data.action = act

    def curve(path, index, group, values):
        fc = act.fcurves.new(path, index=index, action_group=group)
        fc.keyframe_points.add(len(frames))
        co = []
        for fr, v in zip(frames, values):
            co += [float(fr), float(v)]
        fc.keyframe_points.foreach_set('co', co)
        for kp in fc.keyframe_points:
            kp.interpolation = 'LINEAR'
        fc.update()

    for b in ORDER:
        pb = rig.pose.bones[b]
        pb.rotation_mode = 'QUATERNION'
        base = 'pose.bones["%s"].' % b
        for i in range(4):
            curve(base + 'rotation_quaternion', i, b, [ch[b][0][i] for ch in chans])
        if chans[0][b][1] is not None:
            for i in range(3):
                curve(base + 'location', i, b, [ch[b][1][i] for ch in chans])

    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = F_END
    act["speed_mps"] = 0.0

    sc = bpy.context.scene
    sc.render.fps = FPS
    sc.render.fps_base = 1.0
    sc.frame_start = 1
    sc.frame_end = N
    sc.frame_set(1)
    print("anim_script: action '%s' frames 1..%d (loop N=%d), speed_mps=0" % (act.name, F_END, N))


if bpy is not None:
    build()
