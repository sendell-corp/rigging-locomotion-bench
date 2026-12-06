"""Hexapod bug - ATTACK (rear up / foreleg slam + bite), Blender 4.2.

Run:  blender -b rig.blend -P anim_script.py

Creates ONE action named "attack" on the armature "rig" (frames 1..61, frame 61 == frame 1, 24 fps,
speed_mps = 0).  All motion is computed here in plain Python (forward kinematics of the rig + a small
damped-least-squares leg IK) and written as per-frame pose-bone keys, so nothing has to be baked and no
constraints / helpers are left behind.

Beat sheet (24 fps):
   1-3   rest (stance of the rest pose)
   3-16  wind-up: weight shifts back, body rears, both forelegs rise in front of the face (threat pose),
         mandibles open, antennae sweep back
  16-20  coil (held tension)
  20-25  forelegs slam down far in front and pin the ground
  21-28  STRIKE: body drives forward/down over the pinned forelegs, head bites down, mandibles snap shut
  28-35  impact compression and hold
  34-48  recovery: left, then right foreleg steps back to its start spot while the body pulls back
  48-61  settle into the start pose
The four middle/hind feet never move; every planted foot is held exactly by the IK (no sliding), and the
forelegs are only lifted while the centre of mass is over the middle/hind feet.
"""
import math

try:
    import bpy
except ImportError:  # local testing without Blender
    bpy = None

ACTION_NAME = "attack"
FPS = 24
N = 60
F_START = 1
F_END = F_START + N

# ----------------------------------------------------------------------------------------------- math

def v_add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def v_sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def v_scale(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def v_dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def v_cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def v_len(a): return math.sqrt(v_dot(a, a))
def v_lerp(a, b, t): return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t)


def v_norm(a):
    l = v_len(a)
    return (a[0] / l, a[1] / l, a[2] / l) if l > 1e-12 else (0.0, 0.0, 0.0)


def q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def q_conj(q): return (q[0], -q[1], -q[2], -q[3])


def q_norm(q):
    l = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    return (q[0] / l, q[1] / l, q[2] / l, q[3] / l)


def q_rot(q, v):
    w, x, y, z = q
    tx = 2.0 * (y * v[2] - z * v[1])
    ty = 2.0 * (z * v[0] - x * v[2])
    tz = 2.0 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + (y * tz - z * ty),
            v[1] + w * ty + (z * tx - x * tz),
            v[2] + w * tz + (x * ty - y * tx))


def q_axis_angle(axis, ang):
    a = v_norm(axis)
    s = math.sin(ang * 0.5)
    return (math.cos(ang * 0.5), a[0] * s, a[1] * s, a[2] * s)


def q_exp(rv):
    ang = v_len(rv)
    if ang < 1e-12:
        return q_norm((1.0, rv[0] * 0.5, rv[1] * 0.5, rv[2] * 0.5))
    return q_axis_angle(rv, ang)


def q_log(q):
    if q[0] < 0.0:
        q = (-q[0], -q[1], -q[2], -q[3])
    s = math.sqrt(q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if s < 1e-12:
        return (2.0 * q[1], 2.0 * q[2], 2.0 * q[3])
    ang = 2.0 * math.atan2(s, q[0])
    return (q[1] / s * ang, q[2] / s * ang, q[3] / s * ang)


def q_slerp(a, b, t):
    d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
    if d < 0.0:
        b = (-b[0], -b[1], -b[2], -b[3])
    r = q_log(q_mul(q_conj(a), b))
    return q_norm(q_mul(a, q_exp(v_scale(r, t))))


def q_from_rows(m):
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
    return q_norm(q)


# rigid transforms (quat, translation)
def x_mul(A, B): return (q_mul(A[0], B[0]), v_add(A[1], q_rot(A[0], B[1])))
def x_apply(A, p): return v_add(A[1], q_rot(A[0], p))


def x_inv(A):
    qi = q_conj(A[0])
    return (qi, v_scale(q_rot(qi, A[1]), -1.0))


def solve3(A, b):
    (a, bb, c), (d, e, f), (g, h, i) = A
    det = a * (e * i - f * h) - bb * (d * i - f * g) + c * (d * h - e * g)
    inv = 1.0 / det
    x = (b[0] * (e * i - f * h) - bb * (b[1] * i - f * b[2]) + c * (b[1] * h - e * b[2])) * inv
    y = (a * (b[1] * i - f * b[2]) - b[0] * (d * i - f * g) + c * (d * b[2] - b[1] * g)) * inv
    z = (a * (e * b[2] - b[1] * h) - bb * (d * b[2] - b[1] * g) + b[0] * (d * h - e * g)) * inv
    return (x, y, z)


def clamp01(x): return 0.0 if x < 0.0 else (1.0 if x > 1.0 else x)
def smooth(x): x = clamp01(x); return x * x * (3.0 - 2.0 * x)


# ----------------------------------------------------------------------------------------------- curves

class Track:
    """Monotone (PCHIP) cubic through (frame, value) keys, flat at the first/last key."""

    def __init__(self, keys):
        self.x = [float(k[0]) for k in keys]
        self.y = [float(k[1]) for k in keys]
        n = len(keys)
        h = [self.x[i + 1] - self.x[i] for i in range(n - 1)]
        d = [(self.y[i + 1] - self.y[i]) / h[i] for i in range(n - 1)]
        m = [0.0] * n
        for i in range(1, n - 1):
            if d[i - 1] * d[i] > 0.0:
                w1 = 2.0 * h[i] + h[i - 1]
                w2 = h[i] + 2.0 * h[i - 1]
                m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i])
        self.m = m

    def __call__(self, t):
        x, y, m = self.x, self.y, self.m
        if t <= x[0]:
            return y[0]
        if t >= x[-1]:
            return y[-1]
        i = 0
        while t > x[i + 1]:
            i += 1
        h = x[i + 1] - x[i]
        s = (t - x[i]) / h
        h00 = 2 * s ** 3 - 3 * s ** 2 + 1
        h10 = s ** 3 - 2 * s ** 2 + s
        h01 = -2 * s ** 3 + 3 * s ** 2
        h11 = s ** 3 - s ** 2
        return h00 * y[i] + h10 * h * m[i] + h01 * y[i + 1] + h11 * h * m[i + 1]


# ----------------------------------------------------------------------------------------------- rig model

class RigModel:
    def __init__(self, bones):
        """bones: name -> (parent name | None, 4x4 rest matrix rows (armature space), length)"""
        self.parent = {n: b[0] for n, b in bones.items()}
        self.length = {n: b[2] for n, b in bones.items()}
        self.rest = {}
        for n, b in bones.items():
            M = b[1]
            self.rest[n] = (q_from_rows([r[:3] for r in M[:3]]), (M[0][3], M[1][3], M[2][3]))
        order, seen = [], set()

        def visit(n):
            if n in seen:
                return
            p = self.parent[n]
            if p is not None:
                visit(p)
            seen.add(n)
            order.append(n)
        for n in bones:
            visit(n)
        self.order = order
        self.off = {}
        for n in order:
            p = self.parent[n]
            self.off[n] = self.rest[n] if p is None else x_mul(x_inv(self.rest[p]), self.rest[n])

    def fk(self, pose):
        X = {}
        for n in self.order:
            loc, q = pose.get(n, ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)))
            L = x_mul(self.off[n], (q, loc))
            p = self.parent[n]
            X[n] = L if p is None else x_mul(X[p], L)
        return X

    def tail(self, X, n): return x_apply(X[n], (0.0, self.length[n], 0.0))
    def rest_dir(self, n): return q_rot(self.rest[n][0], (0.0, 1.0, 0.0))
    def rest_tail(self, n): return x_apply(self.rest[n], (0.0, self.length[n], 0.0))

    def local_axis(self, n, world_axis):
        """A world-space axis (in the rest pose) expressed in the bone's local frame."""
        return v_norm(q_rot(q_conj(self.rest[n][0]), world_axis))

    def axis_toward(self, n, world_dir):
        """Local axis whose positive rotation swings the bone's tail toward world_dir."""
        return self.local_axis(n, v_cross(self.rest_dir(n), world_dir))


class LegIK:
    """Weighted damped-least-squares IK for coxa-femur-tibia-tarsus with a 'stay close to a preferred pose'
    secondary task in the null space. Effector = tarsus tail (foot head). Foot/toe orientation is set
    separately (fixed to its rest world orientation while in contact)."""

    def __init__(self, rig, chain):
        self.rig = rig
        self.bones = chain[:4]
        self.foot, self.toe = chain[4], chain[5]
        r = rig
        d = [r.rest_dir(b) for b in self.bones]
        dofs = []
        # coxa: fairly free (protraction / retraction and levation), little twist
        dofs.append([((1.0, 0.0, 0.0), 1.0), ((0.0, 1.0, 0.0), 0.25), ((0.0, 0.0, 1.0), 1.0)])
        mob = [(1.0, 0.08, 0.35), (1.0, 0.04, 0.12), (0.7, 0.04, 0.15)]
        for j in range(1, 4):
            h = r.local_axis(self.bones[j], v_cross(d[j - 1], d[j]))
            y = (0.0, 1.0, 0.0)
            k = v_norm(v_cross(h, y))
            mh, my, mk = mob[j - 1]
            dofs.append([(h, mh), (y, my), (k, mk)])
        self.dofs = dofs
        self.ltar = r.length[self.bones[3]]
        # foot in rest
        self.foot_rest_q = r.rest[self.foot][0]
        self.toe_off = v_sub(r.rest_tail(self.toe), r.rest_tail(self.bones[3]))
        self.rest_tarsus_tail = r.rest_tail(self.bones[3])
        self.rest_toe = r.rest_tail(self.toe)

    def chain_fk(self, parentX, qs):
        Xs, X = [], parentX
        for b, q in zip(self.bones, qs):
            X = x_mul(X, x_mul(self.rig.off[b], (q, (0.0, 0.0, 0.0))))
            Xs.append(X)
        return Xs

    def solve(self, parentX, qs, target, prefs, iters=40, ksec=0.15, lam2=1e-4):
        qs = list(qs)
        for it in range(iters + 40):
            secondary = it < iters
            Xs = self.chain_fk(parentX, qs)
            p = x_apply(Xs[3], (0.0, self.ltar, 0.0))
            e = v_sub(target, p)
            if not secondary and v_len(e) < 1e-6:
                break
            cols, mob, axes = [], [], []
            for j in range(4):
                r = v_sub(p, Xs[j][1])
                for ax, m in self.dofs[j]:
                    a = q_rot(Xs[j][0], ax)
                    cols.append(v_cross(a, r))
                    mob.append(m)
            A = [[sum(mob[k] * cols[k][i] * cols[k][jj] for k in range(12)) + (lam2 if i == jj else 0.0)
                  for jj in range(3)] for i in range(3)]
            y = solve3(A, e)
            dth = [mob[k] * v_dot(cols[k], y) for k in range(12)]
            if secondary:
                z = []
                for j in range(4):
                    err = q_log(q_mul(q_conj(qs[j]), prefs[j]))
                    for ax, m in self.dofs[j]:
                        z.append(ksec * m * v_dot(err, ax))
                Jz = (0.0, 0.0, 0.0)
                for k in range(12):
                    Jz = v_add(Jz, v_scale(cols[k], z[k]))
                y2 = solve3(A, Jz)
                dth = [dth[k] + z[k] - mob[k] * v_dot(cols[k], y2) for k in range(12)]
            k = 0
            for j in range(4):
                rv = (0.0, 0.0, 0.0)
                for ax, m in self.dofs[j]:
                    rv = v_add(rv, v_scale(ax, dth[k]))
                    k += 1
                l = v_len(rv)
                if l > 0.25:
                    rv = v_scale(rv, 0.25 / l)
                qs[j] = q_norm(q_mul(qs[j], q_exp(rv)))
        Xs = self.chain_fk(parentX, qs)
        p = x_apply(Xs[3], (0.0, self.ltar, 0.0))
        return qs, Xs, v_len(v_sub(target, p))

    def foot_local(self, Xtarsus, w_contact):
        off_q = self.rig.off[self.foot][0]
        follow = q_mul(Xtarsus[0], off_q)
        want = q_slerp(follow, self.foot_rest_q, w_contact)
        return q_norm(q_mul(q_conj(follow), want))


# ----------------------------------------------------------------------------------------------- choreography

LEGS = {
    "L1": ["coxa_front.L", "femur_front.L", "tibia_front.L", "tarsus_front.L", "foot_front.L", "toe_front.L"],
    "L2": ["coxa_mid.L", "femur_mid.L", "tibia_mid.L", "tarsus_mid.L", "foot_mid.L", "toe_mid.L"],
    "L3": ["coxa_back.L", "femur_back.L", "tibia_back.L", "tarsus_back.L", "foot_back.L", "toe_back.L"],
    "R1": ["coxa_front.R", "femur_front.R", "tibia_front.R", "tarsus_front.R", "foot_front.R", "toe_front.R"],
    "R2": ["coxa_mid.R", "femur_mid.R", "tibia_mid.R", "tarsus_mid.R", "foot_mid.R", "toe_mid.R"],
    "R3": ["coxa_back.R", "femur_back.R", "tibia_back.R", "tarsus_back.R", "foot_back.R", "toe_back.R"],
}

D = math.radians

# key frames of the beat sheet
K_LIFT, K_APEX, K_COIL, K_HIT = 7.0, 16.0, 19.5, 24.5

# body (thorax) offset: Y = backward(+)/forward(-), Z = up; the drop leads the forward lunge so the forelegs
# can land before the centre of mass leaves the 4-leg support
BODY_Y = Track([(1, 0), (2, 0), (10, 0.075), (17, 0.10), (21, 0.11), (25, 0.01), (28, -0.115), (31, -0.128),
                (35, -0.115), (41, -0.065), (48, -0.008), (54, 0.003), (61, 0)])
BODY_Z = Track([(1, 0), (3, 0), (10, -0.02), (17, -0.03), (21, -0.035), (25, -0.125), (28, -0.175), (31, -0.188),
                (35, -0.16), (41, -0.10), (48, -0.02), (54, -0.004), (61, 0)])
BODY_PITCH = Track([(1, 0), (3, 0), (16, -11), (20, -12), (28, 7), (31, 8), (35, 6), (41, 3), (48, 0.5), (54, 0),
                    (61, 0)])
BODY_ROLL = Track([(1, 0), (34, 0), (37.5, 2.0), (44.5, -2.0), (49, 0), (61, 0)])
PRO_PITCH = Track([(1, 0), (4, 0), (16, -18), (19.5, -20), (25, 4), (28, 10), (31, 11), (35, 8), (42, 3), (50, 0), (61, 0)])
NECK_PITCH = Track([(1, 0), (5, 0), (18, -4), (21, -5), (28, 11), (31, 12), (36, 8), (44, 1), (53, 0), (61, 0)])
HEAD_PITCH = Track([(1, 0), (6, 0), (18, -3), (21, -4), (28, 20), (31, 22), (37, 13), (46, 3), (55, 0), (61, 0)])
META_PITCH = Track([(1, 0), (4, 0), (17, 5), (21, 6), (28, -3), (31, -4), (37, -1), (47, 0), (61, 0)])
ABD_BEND = Track([(1, 0), (5, 0), (18, 3), (22, 4), (29, -4), (33, -3), (41, 1), (51, 0), (61, 0)])
MAND_OPEN = Track([(1, 0), (5, 0), (15, 28), (21, 32), (26, 30), (28, -6), (32, -6), (38, -1), (45, 4),
                   (49, -2), (55, 0), (61, 0)])
ANT_BACK = Track([(1, 0), (4, 0), (16, 14), (21, 16), (26, 12), (29, -12), (33, -8), (41, 4), (51, 0), (61, 0)])
ANT_UP = Track([(1, 0), (5, 0), (17, 6), (22, 8), (28, -4), (35, 0), (61, 0)])

# foreleg toe paths (armature space, toe tail); filled in build() from rest positions
FORE = {
    "L1": dict(apex=(0.25, -0.63, 0.39), coil=(0.255, -0.61, 0.42), hit=(0.18, -0.78, None), thit=25.0,
               step=(34.0, 41.0)),
    "R1": dict(apex=(-0.22, -0.63, 0.39), coil=(-0.225, -0.62, 0.42), hit=(-0.18, -0.80, None), thit=K_HIT,
               step=(41.0, 48.0)),
}


def bezier(p0, p1, p2, p3, u):
    a = (1 - u) ** 3
    b = 3 * u * (1 - u) ** 2
    c = 3 * u * u * (1 - u)
    d = u ** 3
    return tuple(a * p0[i] + b * p1[i] + c * p2[i] + d * p3[i] for i in range(3))


def swing(a, b, u, lift):
    sh = smooth((u - 0.22) / 0.6)
    z = a[2] + (b[2] - a[2]) * sh + lift * math.sin(math.pi * clamp01(u)) ** 2
    return (a[0] + (b[0] - a[0]) * sh, a[1] + (b[1] - a[1]) * sh, z)


def fore_toe(t, rest, P):
    apex, coil, hit = P["apex"], P["coil"], P["hit"]
    s0, s1 = P["step"]
    if t <= K_LIFT:
        return rest
    if t <= K_APEX:
        u = (t - K_LIFT) / (K_APEX - K_LIFT)
        sz = smooth(u)
        sh = smooth((u - 0.1) / 0.9)
        return (rest[0] + (apex[0] - rest[0]) * sh, rest[1] + (apex[1] - rest[1]) * sh,
                rest[2] + (apex[2] - rest[2]) * sz)
    if t <= K_COIL:
        return v_lerp(apex, coil, smooth((t - K_APEX) / (K_COIL - K_APEX)))
    t_hit = P["thit"]
    if t <= t_hit:
        u = smooth((t - K_COIL) / (t_hit - K_COIL))
        return bezier(coil, v_add(coil, (0.0, -0.03, 0.06)), v_add(hit, (0.0, 0.0, 0.17)), hit, u)
    if t <= s0:
        return hit
    if t <= s1:
        return swing(hit, rest, (t - s0) / (s1 - s0), 0.11)
    return rest


RAISE_FEMUR, RAISE_TIBIA = 45.0, 30.0


def fore_raise(t, P):
    if t <= K_LIFT:
        return 0.0
    if t <= K_APEX:
        return smooth((t - K_LIFT) / (K_APEX - K_LIFT))
    if t <= K_COIL:
        return 1.0
    pin = 0.45  # keep the knees up while pinning
    if t <= P["thit"]:
        return 1.0 - (1.0 - pin) * smooth((t - K_COIL) / (P["thit"] - K_COIL))
    s0, s1 = P["step"]
    if t <= s0:
        return pin
    if t <= s1:
        u = (t - s0) / (s1 - s0)
        return pin * (1.0 - smooth(u)) + 0.35 * math.sin(math.pi * u)
    return 0.0


def build(rig):
    """Returns list of poses for frames F_START..F_END: each pose = name -> (loc, quat)."""
    ID = (1.0, 0.0, 0.0, 0.0)
    Z3 = (0.0, 0.0, 0.0)
    X = (1.0, 0.0, 0.0)
    legs = {k: LegIK(rig, c) for k, c in LEGS.items()}
    for k, P in FORE.items():
        rt = legs[k].rest_toe
        P["hit"] = (P["hit"][0], P["hit"][1], rt[2])
    thorax_q = rig.rest["thorax"][0]
    ax_pitch = {n: rig.local_axis(n, X) for n in ["thorax", "prothorax", "neck", "head", "metathorax",
                                                    "abdomen_1", "abdomen_2", "abdomen_3", "abdomen_4"]}
    ax_roll = rig.local_axis("thorax", (0.0, -1.0, 0.0))
    mand = {}
    for s, side in (("L", 1.0), ("R", -1.0)):
        for i in (1, 2):
            n = "mandible_%d.%s" % (i, s)
            mand[n] = rig.axis_toward(n, (side, 0.0, 0.0))
    ant = {}
    for s in "LR":
        for i in range(1, 7):
            n = "antenna_%d.%s" % (i, s)
            ant[n] = (i, rig.axis_toward(n, (0.0, 1.0, 0.0)), rig.axis_toward(n, (0.0, 0.0, 1.0)))

    # forelegs: while raised, prefer a lifted knee (femur up) with the tibia folded down (threat pose)
    raise_ax = {}
    for k in FORE:
        ch = LEGS[k]
        raise_ax[k] = (rig.axis_toward(ch[1], (0.0, 0.0, 1.0)), rig.axis_toward(ch[2], (0.0, 0.0, -1.0)))

    leg_q = {k: [ID, ID, ID, ID] for k in legs}
    frames = []
    report = {"ik_err": 0.0}
    for f in range(F_START, F_END):
        t = float(f)
        pose = {}
        off = (0.0, BODY_Y(t), BODY_Z(t))
        pose["thorax"] = (q_rot(q_conj(thorax_q), off),
                          q_mul(q_axis_angle(ax_pitch["thorax"], D(BODY_PITCH(t))),
                                q_axis_angle(ax_roll, D(BODY_ROLL(t)))))
        pose["prothorax"] = (Z3, q_axis_angle(ax_pitch["prothorax"], D(PRO_PITCH(t))))
        pose["neck"] = (Z3, q_axis_angle(ax_pitch["neck"], D(NECK_PITCH(t))))
        pose["head"] = (Z3, q_axis_angle(ax_pitch["head"], D(HEAD_PITCH(t))))
        pose["metathorax"] = (Z3, q_axis_angle(ax_pitch["metathorax"], D(META_PITCH(t))))
        for i in range(1, 5):
            n = "abdomen_%d" % i
            pose[n] = (Z3, q_axis_angle(ax_pitch[n], D(ABD_BEND(t - 0.8 * i)) * (0.6 + 0.15 * i)))
        for n, ax in mand.items():
            a = MAND_OPEN(t) * (1.0 if n.startswith("mandible_1") else 0.35)
            pose[n] = (Z3, q_axis_angle(ax, D(a)))
        for n, (i, axb, axu) in ant.items():
            tl = t - 0.7 * i
            pose[n] = (Z3, q_mul(q_axis_angle(axb, D(ANT_BACK(tl)) * 0.45),
                                 q_axis_angle(axu, D(ANT_UP(tl)) * 0.3)))
        Xb = rig.fk(pose)
        for k, leg in legs.items():
            if k in FORE:
                toe = fore_toe(t, leg.rest_toe, FORE[k])
            else:
                toe = leg.rest_toe
            hgt = toe[2] - leg.rest_toe[2]
            w = 1.0 - 0.6 * smooth(hgt / 0.2)
            target = v_sub(toe, leg.toe_off)
            parentX = Xb[rig.parent[leg.bones[0]]]
            prefs = [ID, ID, ID, ID]
            if k in FORE:
                r = fore_raise(t, FORE[k])
                prefs[1] = q_axis_angle(raise_ax[k][0], D(RAISE_FEMUR) * r)
                prefs[2] = q_axis_angle(raise_ax[k][1], D(RAISE_TIBIA) * r)
            qs, Xs, err = leg.solve(parentX, leg_q[k], target, prefs)
            report["ik_err"] = max(report["ik_err"], err)
            leg_q[k] = qs
            for b, q in zip(leg.bones, qs):
                pose[b] = (Z3, q)
            pose[leg.foot] = (Z3, leg.foot_local(Xs[3], w))
            pose[leg.toe] = (Z3, ID)
        frames.append(pose)
    frames.append(frames[0])  # frame F_END == frame F_START
    return frames, report


# ----------------------------------------------------------------------------------------------- Blender

def rig_from_blender(arm):
    bones = {}
    for b in arm.bones:
        M = [list(r) for r in b.matrix_local]
        bones[b.name] = (b.parent.name if b.parent else None, M, b.length)
    return RigModel(bones)


def write_action(obj, frames):
    act = bpy.data.actions.get(ACTION_NAME)
    if act is not None:
        bpy.data.actions.remove(act)
    act = bpy.data.actions.new(ACTION_NAME)
    act.use_fake_user = True
    names = [pb.name for pb in obj.pose.bones]
    nf = len(frames)
    for pb in obj.pose.bones:
        pb.rotation_mode = 'QUATERNION'
        pb.location = (0.0, 0.0, 0.0)
        pb.rotation_quaternion = (1.0, 0.0, 0.0, 0.0)
        pb.scale = (1.0, 1.0, 1.0)
    for n in names:
        locs, quats = [], []
        prev = None
        for pose in frames:
            loc, q = pose.get(n, ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)))
            if prev is not None and sum(a * b for a, b in zip(prev, q)) < 0.0:
                q = (-q[0], -q[1], -q[2], -q[3])
            prev = q
            locs.append(loc)
            quats.append(q)
        quats[-1] = quats[0]
        locs[-1] = locs[0]
        chans = [("location", 3, locs), ("rotation_quaternion", 4, quats)]
        for path, cnt, vals in chans:
            for i in range(cnt):
                fc = act.fcurves.new('pose.bones["%s"].%s' % (n, path), index=i, action_group=n)
                fc.keyframe_points.add(nf)
                co = []
                for fi in range(nf):
                    co += [float(F_START + fi), float(vals[fi][i])]
                fc.keyframe_points.foreach_set("co", co)
                for kp in fc.keyframe_points:
                    kp.interpolation = 'LINEAR'
                fc.update()
    act.use_frame_range = True
    act.frame_start = F_START
    act.frame_end = F_END
    act["speed_mps"] = 0.0
    if obj.animation_data is None:
        obj.animation_data_create()
    obj.animation_data.action = act
    return act


def main():
    obj = bpy.data.objects["rig"]
    sc = bpy.context.scene
    sc.render.fps = FPS
    sc.render.fps_base = 1.0
    sc.frame_start = F_START
    sc.frame_end = F_END - 1
    rig = rig_from_blender(obj.data)
    frames, report = build(rig)
    act = write_action(obj, frames)
    sc.frame_set(F_START)
    print("attack action written: frames %d..%d, max IK error %.2e m" % (act.frame_start, act.frame_end,
                                                                          report["ik_err"]))


if bpy is not None:
    main()
