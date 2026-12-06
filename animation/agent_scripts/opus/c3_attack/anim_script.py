"""Centaur 'attack': a two-handed overhead hammer-fist smash, performed in place.

Run:  blender -b rig.blend -P anim_script.py

Beats (24 fps, frames 1..49, frame 49 == frame 1):
  1-16   anticipation: horse body sits back, human torso arches back, both arms rise overhead
  16-26  strike: body lunges forward, torso whips down, both fists hammer forward (impact ~f25-26)
  26-29  impact shudder / follow-through settle
  29-48  recovery back to the guard pose (held on 48-49)

All four hooves stay planted (analytic leg IK, hooves locked at their rest placement).
Every frame is computed in pure Python and baked straight into pose-bone fcurves, so there
are no constraints, drivers or helper objects to clean up.
"""
import math
import json

try:
    import bpy
except ImportError:          # imported by a local preview tool, outside Blender
    bpy = None

ACTION_NAME = "attack"
N = 48                       # loop length; frames 1..N play, frame N+1 equals frame 1
F_END = N + 1

# ----------------------------------------------------------------------------------------
# small linear algebra (3-vectors as tuples, 3x3 matrices as tuples of rows)
# ----------------------------------------------------------------------------------------

def vadd(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def vsub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def vmul(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def vlen(a): return math.sqrt(dot(a, a))


def norm(a):
    l = vlen(a)
    return vmul(a, 1.0 / l) if l > 1e-12 else (0.0, 0.0, 0.0)


def mmul(A, B):
    return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def mvec(A, v):
    return (dot(A[0], v), dot(A[1], v), dot(A[2], v))


def mT(A):
    return tuple(tuple(A[j][i] for j in range(3)) for i in range(3))


def mcols(x, y, z):
    return ((x[0], y[0], z[0]), (x[1], y[1], z[1]), (x[2], y[2], z[2]))


def mcol(A, i):
    return (A[0][i], A[1][i], A[2][i])


M_IDENT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
T_IDENT = (M_IDENT, (0.0, 0.0, 0.0))


def rot_axis(axis, ang):
    x, y, z = norm(axis)
    c, s = math.cos(ang), math.sin(ang)
    C = 1.0 - c
    return ((c + x * x * C, x * y * C - z * s, x * z * C + y * s),
            (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
            (z * x * C - y * s, z * y * C + x * s, c + z * z * C))


def euler_w(rx, ry, rz):
    """Rotation about the (rest) world axes, degrees, applied X then Y then Z."""
    R = rot_axis((1, 0, 0), math.radians(rx))
    if ry:
        R = mmul(rot_axis((0, 1, 0), math.radians(ry)), R)
    if rz:
        R = mmul(rot_axis((0, 0, 1), math.radians(rz)), R)
    return R


def swing(a, b):
    """Smallest rotation taking unit vector a onto unit vector b."""
    ax = cross(a, b)
    s = vlen(ax)
    c = max(-1.0, min(1.0, dot(a, b)))
    if s < 1e-9:
        return M_IDENT
    return rot_axis(ax, math.atan2(s, c))


def ortho(M):
    """Gram-Schmidt on the columns (keeps y exact)."""
    y = norm(mcol(M, 1))
    x = mcol(M, 0)
    x = norm(vsub(x, vmul(y, dot(x, y))))
    z = cross(x, y)
    return mcols(x, y, z)


def mat_to_quat(M):
    m00, m01, m02 = M[0]
    m10, m11, m12 = M[1]
    m20, m21, m22 = M[2]
    tr = m00 + m11 + m22
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = (0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s)
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2
        q = ((m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s)
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2
        q = ((m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s)
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2
        q = ((m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s)
    l = math.sqrt(sum(c * c for c in q))
    return tuple(c / l for c in q)


# rigid transforms (R, t)
def tmul(A, B): return (mmul(A[0], B[0]), vadd(mvec(A[0], B[1]), A[1]))


def tinv(A):
    RT = mT(A[0])
    return (RT, vmul(mvec(RT, A[1]), -1.0))


def tapply(A, p): return vadd(mvec(A[0], p), A[1])


# ----------------------------------------------------------------------------------------
# rig description + forward kinematics (mirrors Blender's pose evaluation for this rig:
# unconnected bones, full rotation/scale inheritance, local location)
# ----------------------------------------------------------------------------------------

class Rig:
    def __init__(self, bones):
        self.b = {d["name"]: d for d in bones}
        order, seen = [], set()

        def visit(n):
            if n in seen:
                return
            p = self.b[n]["parent"]
            if p:
                visit(p)
            seen.add(n)
            order.append(n)

        for d in bones:
            visit(d["name"])
        self.order = order
        self.M = {n: d["M"] for n, d in self.b.items()}
        self.ML = {n: (d["M"], tuple(d["head"])) for n, d in self.b.items()}
        self.rel = {}
        for n in order:
            p = self.b[n]["parent"]
            self.rel[n] = tmul(tinv(self.ML[p]), self.ML[n]) if p else self.ML[n]

    def parent(self, n):
        return self.b[n]["parent"]

    def length(self, n):
        return self.b[n]["length"]

    def fk(self, basis):
        pose = {}
        for n in self.order:
            p = self.b[n]["parent"]
            B = basis.get(n, T_IDENT)
            pose[n] = tmul(tmul(pose[p], self.rel[n]) if p else self.rel[n], B)
        return pose

    def unposed(self, pose, n):
        """Pose of bone n with identity basis, given its parent's pose."""
        p = self.b[n]["parent"]
        return tmul(pose[p], self.rel[n]) if p else self.rel[n]


def rig_from_blender():
    ob = bpy.data.objects["rig"]
    bones = []
    for b in ob.data.bones:
        M = b.matrix_local
        bones.append(dict(name=b.name, parent=b.parent.name if b.parent else None,
                          head=tuple(b.head_local), tail=tuple(b.tail_local), length=b.length,
                          M=ortho(tuple(tuple(M[i][j] for j in range(3)) for i in range(3)))))
    return Rig(bones)


def rig_from_info(path):
    """Rest data dumped earlier (rig_info.json) -- only used by the local preview tool."""
    with open(path) as fh:
        info = json.load(fh)
    bones = []
    for d in info["bones"]:
        bones.append(dict(name=d["name"], parent=d["parent"], head=tuple(d["head"]), tail=tuple(d["tail"]),
                          length=d["length"], M=ortho(mcols(d["x_axis"], d["y_axis"], d["z_axis"]))))
    return Rig(bones)


# ----------------------------------------------------------------------------------------
# timing: monotone cubic (PCHIP) channels built from guard / top-of-windup / hit values
# ----------------------------------------------------------------------------------------

def pchip(keys, f):
    xs = [k[0] for k in keys]
    ys = [k[1] for k in keys]
    n = len(xs)
    if f <= xs[0]:
        return ys[0]
    if f >= xs[-1]:
        return ys[-1]
    h = [xs[i + 1] - xs[i] for i in range(n - 1)]
    d = [(ys[i + 1] - ys[i]) / h[i] for i in range(n - 1)]
    m = [0.0] * n
    for i in range(1, n - 1):
        if d[i - 1] * d[i] > 0:
            w1 = 2 * h[i] + h[i - 1]
            w2 = h[i] + 2 * h[i - 1]
            m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i])
    i = 0
    while i < n - 2 and xs[i + 1] <= f:
        i += 1
    t = (f - xs[i]) / h[i]
    t2, t3 = t * t, t * t * t
    return ((2 * t3 - 3 * t2 + 1) * ys[i] + (t3 - 2 * t2 + t) * h[i] * m[i]
            + (-2 * t3 + 3 * t2) * ys[i + 1] + (t3 - t2) * h[i] * m[i + 1])


F_TOP = 16       # top of the wind-up for the arms (other parts are offset around it)
F_REST = 48      # everything is back in the guard pose here (and held to frame N+1)

# normalised strike profile per frame after the top: 0 = wind-up pose, 1 = hit pose.
# Accelerates into the impact (~k=9), overshoots slightly and stops over ~3 frames.
STRIKE = (0.00, 0.015, 0.05, 0.11, 0.20, 0.32, 0.47, 0.645, 0.82, 0.965, 1.04, 1.058, 1.062, 1.06)
# softer, lagging profile for passive parts (tail)
SOFT = (0.00, 0.01, 0.04, 0.09, 0.16, 0.26, 0.38, 0.52, 0.66, 0.79, 0.90, 0.97, 1.01, 1.02)


def channel_keys(g, t, h, o=0.0, prof=STRIKE):
    ft = F_TOP + o
    keys = [(1.0, g), (ft - 3.5, g + 0.88 * (t - g))]
    for k, s in enumerate(prof):
        keys.append((ft + k, t + (h - t) * s))
    lf, lv = keys[-1]
    keys.append((lf + 0.5 * (F_REST - lf), g + 0.2 * (lv - g)))
    keys.append((float(F_REST), g))
    keys.append((float(F_END), g))
    return keys


# name: (guard, top of wind-up, hit, frame offset, profile)
# angles in degrees about rest-world axes relative to the parent: +X = pitch forward/down,
# +Y = lean to the creature's left, +Z = turn to the creature's left.  Distances in metres.
CHANNELS = {
    # horse body: sits back on the wind-up, lunges forward/down on the strike (leads by 2 f)
    "pel_dy":    (0.0, 0.03, -0.045, -2, STRIKE),     # +Y = backwards
    "pel_dz":    (-0.01, -0.05, -0.012, -2, STRIKE),
    "pel_rx":    (0.0, -0.5, 0.6, -2, STRIKE),
    "spine_rx":  (0.0, -0.2, 0.25, -2, STRIKE),
    "fc_tilt":   (0.0, -2.0, 8.0, -2, STRIKE),         # front cannon tilt (top forward = +)
    "hc_tilt":   (0.0, -2.0, 4.0, -2, STRIKE),         # hind cannon tilt
    # human torso: arch back, then whip forward (leads the arms by 1 f)
    "torso1_rx": (4.0, -12.0, 14.0, -1, STRIKE),
    "torso2_rx": (3.0, -9.0, 11.0, -1, STRIKE),
    "torso3_rx": (2.0, -6.0, 6.0, -0.5, STRIKE),
    "torso2_rz": (0.0, 3.0, -2.0, -1, STRIKE),
    # neck/head keep the eyes on the target
    "neck1_rx":  (0.0, 12.0, -14.0, -0.5, STRIKE),
    "neck2_rx":  (0.0, 10.0, -12.0, -0.5, STRIKE),
    "head_rx":   (2.0, 8.0, -6.0, 0, STRIKE),
    "head_ry":   (0.0, 5.0, 0.0, 0, STRIKE),
    # shoulders
    "clav_e":    (0.0, 16.0, 4.0, 0, STRIKE),          # elevation
    "clav_p":    (4.0, -4.0, 14.0, 0, STRIKE),         # protraction (forward)
    # wrists, in the chest frame: sagittal swing angle from straight down towards forward,
    # shoulder-to-wrist distance, and distance of the wrist from the mid-plane
    "arm_th":    (60.0, 172.0, 104.0, 0, STRIKE),
    "arm_r":     (0.40, 0.665, 0.675, 0, STRIKE),
    "arm_x":     (0.19, 0.20, 0.075, 0, STRIKE),
    # elbow pole direction (left arm, chest frame; mirrored for the right).  Close to the
    # no-twist direction (0, cos th, -sin th) of a pure forward swing, flared outwards a bit.
    "pole_x":    (0.5, 0.7, 0.45, 0, STRIKE),
    "pole_y":    (0.6, -0.7, 0.0, 0, STRIKE),
    "pole_z":    (-1.0, 0.0, -1.0, 0, STRIKE),
    # tail: lifts on the wind-up, lashes down after the hit (lags)
    "tail_rx":   (0.0, 7.0, -6.0, 2, SOFT),
    "tail_rz":   (0.0, 3.0, -3.0, 2, SOFT),
}

_KEYS = {k: channel_keys(*v) for k, v in CHANNELS.items()}

# impact shudder added on top of the channels: the body sags and the head/torso jolt as the
# fists land, the hands rebound a little, the tail lashes late.  name: (amplitude, delay)
F_IMPACT = 25.0
IMPACT = {
    "pel_dz": (-0.008, 0.0),
    "fc_tilt": (1.5, 0.0),
    "torso1_rx": (1.5, 0.0),
    "neck1_rx": (2.0, 0.5),
    "head_rx": (2.5, 1.0),
    "arm_th": (3.0, 0.5),
    "tail_rx": (-4.0, 2.0),
}


def impact_bump(f, delay):
    """0 before the impact, smooth rise to 1 about 2.5 frames later, then decays."""
    x = (f - F_IMPACT - delay) / 2.5
    if x <= 0:
        return 0.0
    fade = min(1.0, max(0.0, (F_REST - 2 - f) / 8.0))
    return x ** 3 * math.exp(3.0 * (1.0 - x)) * fade * fade * (3 - 2 * fade)


def chan(name, f):
    v = pchip(_KEYS[name], f)
    if name in IMPACT:
        amp, delay = IMPACT[name]
        v += amp * impact_bump(f, delay)
    return v


# ----------------------------------------------------------------------------------------
# pose construction
# ----------------------------------------------------------------------------------------

LEGS = {  # chain (upper, lower, cannon, hoof, toe), knee pole direction (world), tilt channel
    "FL": (("fore_upper.L", "fore_lower.L", "fore_cannon.L", "fore_hoof.L", "fore_toe.L"), (0, 1, 0), "fc_tilt"),
    "FR": (("fore_upper.R", "fore_lower.R", "fore_cannon.R", "fore_hoof.R", "fore_toe.R"), (0, 1, 0), "fc_tilt"),
    "HL": (("hind_thigh.L", "hind_shin.L", "hind_cannon.L", "hind_hoof.L", "hind_toe.L"), (0, -1, 0), "hc_tilt"),
    "HR": (("hind_thigh.R", "hind_shin.R", "hind_cannon.R", "hind_hoof.R", "hind_toe.R"), (0, -1, 0), "hc_tilt"),
}
ARMS = {
    "L": (("clavicle.L", "arm_upper.L", "arm_lower.L", "hand.L"), 1.0),
    "R": (("clavicle.R", "arm_upper.R", "arm_lower.R", "hand.R"), -1.0),
}
WARN = []


def rest_rot_basis(rig, n, R, dloc=None):
    """Basis for a rotation R expressed in rest-world axes (relative to the parent)."""
    M = rig.M[n]
    Rb = mmul(mT(M), mmul(R, M))
    tb = mvec(mT(M), dloc) if dloc else (0.0, 0.0, 0.0)
    return (Rb, tb)


def set_world_rot(rig, pose, basis, n, D):
    P = rig.unposed(pose, n)
    basis[n] = (mmul(mT(P[0]), D), (0.0, 0.0, 0.0))
    pose[n] = (D, P[1])


def two_bone(S, T, a, b, pole):
    dv = vsub(T, S)
    d = vlen(dv)
    u = norm(dv)
    dc = min(max(d, abs(a - b) + 1e-4), (a + b) * 0.9999)
    x = (a * a - b * b + dc * dc) / (2 * dc)
    hh = math.sqrt(max(a * a - x * x, 0.0))
    v = norm(vsub(pole, vmul(u, dot(pole, u))))
    E = vadd(vadd(S, vmul(u, x)), vmul(v, hh))
    return E, vadd(S, vmul(u, dc)), d - dc, u, v


def solve_leg(rig, pose, basis, chain, pole, tilt_deg, f):
    up, lo, ca, ho, _toe = chain
    a, b, c = rig.length(up), rig.length(lo), rig.length(ca)
    H = rig.unposed(pose, up)[1]                         # hip / shoulder joint
    F = rig.ML[ho][1]                                    # fetlock: hoof stays at rest
    uC = vmul(mcol(rig.M[ca], 1), -1.0)                  # fetlock -> carpus/hock (rest)
    uC = mvec(rot_axis((1, 0, 0), math.radians(tilt_deg)), uC)
    reach = (a + b) * 0.998
    if vlen(vsub(H, vadd(F, vmul(uC, c)))) > reach:
        # too far: tilt the cannon about the fetlock towards the hip until it fits
        k = cross(uC, vsub(H, F))
        amax = math.atan2(vlen(k), dot(uC, norm(vsub(H, F))))
        lo_a, hi_a = 0.0, amax
        for _ in range(40):
            mid = 0.5 * (lo_a + hi_a)
            u2 = mvec(rot_axis(k, mid), uC)
            if vlen(vsub(H, vadd(F, vmul(u2, c)))) > reach:
                lo_a = mid
            else:
                hi_a = mid
        uC = mvec(rot_axis(k, hi_a), uC)
    C = vadd(F, vmul(uC, c))
    E, Cn, miss, _u, _v = two_bone(H, C, a, b, pole)
    if miss > 1e-4:
        WARN.append("f%d %s unreachable by %.3f m" % (f, up, miss))
    for n, y_new in ((up, norm(vsub(E, H))), (lo, norm(vsub(Cn, E))), (ca, vmul(uC, -1.0))):
        D = mmul(swing(mcol(rig.M[n], 1), y_new), rig.M[n])
        set_world_rot(rig, pose, basis, n, D)
    set_world_rot(rig, pose, basis, ho, rig.M[ho])


def solve_arm(rig, pose, basis, chain, side, f):
    _cl, up, lo, hand = chain
    a, b = rig.length(up), rig.length(lo)
    chest = tmul(pose["torso3"], tinv(rig.ML["torso3"]))   # chest delta from rest
    S = rig.unposed(pose, up)[1]
    S_rest = rig.ML[up][1]
    th = math.radians(chan("arm_th", f))
    r = chan("arm_r", f)
    dx = side * chan("arm_x", f) - S_rest[0]
    rho = math.sqrt(max(r * r - dx * dx, 1e-4))
    off = (dx, -rho * math.sin(th), -rho * math.cos(th))
    W = vadd(S, mvec(chest[0], off))
    pole = mvec(chest[0], (side * chan("pole_x", f), chan("pole_y", f), chan("pole_z", f)))
    E, Wn, miss, u, v = two_bone(S, W, a, b, pole)
    if miss > 1e-4:
        WARN.append("f%d %s unreachable by %.3f m" % (f, up, miss))
    n_hinge = vmul(norm(cross(u, v)), -1.0)              # elbow hinge axis (bone X)
    for n, y_new in ((up, norm(vsub(E, S))), (lo, norm(vsub(Wn, E)))):
        x = norm(vsub(n_hinge, vmul(y_new, dot(n_hinge, y_new))))
        set_world_rot(rig, pose, basis, n, mcols(x, y_new, cross(x, y_new)))
    # hand keeps its rest relation to the forearm, with a little wrist cock on the swing
    basis[hand] = rest_rot_basis(rig, hand, M_IDENT)
    pose[hand] = tmul(rig.unposed(pose, hand), basis[hand])


def pose_frame(rig, f):
    basis = {}
    basis["pelvis"] = rest_rot_basis(rig, "pelvis", euler_w(chan("pel_rx", f), 0, 0),
                                     (0.0, chan("pel_dy", f), chan("pel_dz", f)))
    sp = chan("spine_rx", f)
    for n in ("spine1", "spine2", "spine3"):
        basis[n] = rest_rot_basis(rig, n, euler_w(sp, 0, 0))
    basis["torso1"] = rest_rot_basis(rig, "torso1", euler_w(chan("torso1_rx", f), 0, 0))
    basis["torso2"] = rest_rot_basis(rig, "torso2", euler_w(chan("torso2_rx", f), 0, chan("torso2_rz", f)))
    basis["torso3"] = rest_rot_basis(rig, "torso3", euler_w(chan("torso3_rx", f), 0, 0))
    basis["neck1"] = rest_rot_basis(rig, "neck1", euler_w(chan("neck1_rx", f), 0, 0))
    basis["neck2"] = rest_rot_basis(rig, "neck2", euler_w(chan("neck2_rx", f), 0, 0))
    basis["head"] = rest_rot_basis(rig, "head", euler_w(chan("head_rx", f), chan("head_ry", f), 0))
    e, p = chan("clav_e", f), chan("clav_p", f)
    basis["clavicle.L"] = rest_rot_basis(rig, "clavicle.L", euler_w(0, -e, -p))
    basis["clavicle.R"] = rest_rot_basis(rig, "clavicle.R", euler_w(0, e, p))
    trx, trz = chan("tail_rx", f), chan("tail_rz", f)
    for i, n in enumerate(("tail1", "tail2", "tail3", "tail4")):
        basis[n] = rest_rot_basis(rig, n, euler_w(trx * (0.6 + 0.2 * i), 0, trz * (0.6 + 0.2 * i)))

    pose = rig.fk(basis)
    for leg, (chain, pole, tilt) in LEGS.items():
        solve_leg(rig, pose, basis, chain, pole, chan(tilt, f), f)
    for side_name, (chain, side) in ARMS.items():
        solve_arm(rig, pose, basis, chain, side, f)
    pose = rig.fk(basis)
    return basis, pose


def compute_all(rig):
    out = {}
    for f in range(1, F_END + 1):
        out[f] = pose_frame(rig, f)
    return out


# ----------------------------------------------------------------------------------------
# Blender: bake into the action
# ----------------------------------------------------------------------------------------

def write_action(rig, frames):
    ob = bpy.data.objects["rig"]
    old = bpy.data.actions.get(ACTION_NAME)
    if old is not None:
        bpy.data.actions.remove(old)
    act = bpy.data.actions.new(ACTION_NAME)
    if ob.animation_data is None:
        ob.animation_data_create()
    ob.animation_data.action = act
    fr = sorted(frames)
    for n in rig.order:
        pb = ob.pose.bones[n]
        pb.rotation_mode = "QUATERNION"
        quats, prev = [], None
        for f in fr:
            q = mat_to_quat(frames[f][0].get(n, T_IDENT)[0])
            if prev is not None and sum(x * y for x, y in zip(prev, q)) < 0:
                q = tuple(-x for x in q)
            quats.append(q)
            prev = q
        path = 'pose.bones["%s"]' % n
        chans = [(".rotation_quaternion", i, [q[i] for q in quats]) for i in range(4)]
        if n == "pelvis":
            chans += [(".location", i, [frames[f][0][n][1][i] for f in fr]) for i in range(3)]
        for suffix, idx, vals in chans:
            fc = act.fcurves.new(path + suffix, index=idx, action_group=n)
            fc.keyframe_points.add(len(fr))
            co = []
            for f, v in zip(fr, vals):
                co += [float(f), float(v)]
            fc.keyframe_points.foreach_set("co", co)
            for kp in fc.keyframe_points:
                kp.interpolation = "LINEAR"
            fc.update()
    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = F_END
    act["speed_mps"] = 0.0
    sc = bpy.context.scene
    sc.render.fps = 24
    sc.render.fps_base = 1.0
    sc.frame_start = 1
    sc.frame_end = F_END
    return act


def verify(rig, frames):
    ob = bpy.data.objects["rig"]
    sc = bpy.context.scene
    err = 0.0
    for f in (1, 10, 16, 20, 23, 27, 35, F_END):
        sc.frame_set(f)
        for n in rig.order:
            err = max(err, vlen(vsub(tuple(ob.pose.bones[n].head), frames[f][1][n][1])))
    sc.frame_set(1)
    print("ATTACK-SCRIPT verify: max bone-head deviation vs. solver = %.6f m" % err)


def main():
    rig = rig_from_blender()
    frames = compute_all(rig)
    write_action(rig, frames)
    verify(rig, frames)
    for w in WARN[:10]:
        print("ATTACK-SCRIPT warning:", w)


if bpy is not None and __name__ == "__main__":
    main()
