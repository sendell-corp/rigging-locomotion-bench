# Attack for criatura-5 (brute gorilla): a looping right haymaker from the knuckle stance.
# The gorilla loads onto its left knuckle, rolls the chest open and cocks the right fist back above
# its shoulder hump (anticipation), then the chest unwinds and dives while the fist is driven forward
# and down (hit), holds, pulls back and plants the knuckle again, settling into the start pose.
#
# Everything is solved here in plain Python (FK for spine/head, analytic IK for the limbs) and written
# straight into pose-bone keyframes (one key per frame), so nothing needs baking.
# Planted limbs never slide, not even at the mesh level: feet, shins, the planted hands and their
# forearms keep a fixed world transform; the pelvis is solved so the hips stay on the spheres
# around the fixed knees, and the clavicles so the shoulders stay on the spheres around the fixed
# elbows.
#
#   blender -b rig.blend -P anim_script.py

import bpy
import math
from mathutils import Vector, Quaternion, Matrix, Euler

ACTION_NAME = "attack"
N = 54                      # loop length; frame 1 + N == frame 1
F_END = 1 + N

rig = bpy.data.objects["rig"]
body = bpy.data.objects["body"]
arm = rig.data

# ---------------------------------------------------------------- rest data (armature space)
REST_H, REST_T, REST_Q, PARENT = {}, {}, {}, {}
for b in arm.bones:
    REST_H[b.name] = b.head_local.copy()
    REST_T[b.name] = b.tail_local.copy()
    REST_Q[b.name] = b.matrix_local.to_quaternion()
    PARENT[b.name] = b.parent.name if b.parent else None
BONES = [b.name for b in arm.bones]
IDQ = Quaternion()


def E(p=0.0, r=0.0, y=0.0):
    """Rotation in armature axes, degrees: p about X (+ = nose down), r about Y (+ = top to +X), y about Z (+ = turn left)."""
    return Euler((math.radians(p), math.radians(r), math.radians(y)), 'XYZ').to_quaternion()


def rest_vec(name):
    return REST_T[name] - REST_H[name]


def frame3(a, n):
    a = a.normalized()
    n = (n - a * a.dot(n)).normalized()
    return Matrix((a, n, a.cross(n))).transposed()


# ---------------------------------------------------------------- base stance: feet pressed flat
# In the rest pose the soles hover 2-3 cm above the ground. Lower each foot (pure translation) so
# its lowest vertex sits a few millimetres above z = 0.
def foot_drop():
    mw = body.matrix_world
    names = {g.index: g.name for g in body.vertex_groups}
    low = {"L": 1e9, "R": 1e9}
    for v in body.data.vertices:
        if not v.groups:
            continue
        g = names[max(v.groups, key=lambda g: g.weight).group]
        side = g[-1:]
        if g[:-2] in ("foot", "toe", "shin") and side in low:
            low[side] = min(low[side], (mw @ v.co).z)
    return {s: max(0.0, low[s] - 0.004) if low[s] < 0.2 else 0.0 for s in low}


DROP = foot_drop()


class Limb:
    """Two-bone chain upper -> lower (lower.tail = end effector)."""

    def __init__(self, upper, lower):
        self.upper, self.lower = upper, lower
        S0, K0, W0 = REST_H[upper], REST_T[upper], REST_T[lower]
        self.l1 = (K0 - S0).length
        self.l2 = (W0 - K0).length
        self.L = self.l1 + self.l2
        u0 = (W0 - S0).normalized()
        a0 = K0 - S0
        self.pole0 = (a0 - u0 * a0.dot(u0)).normalized()
        n0 = rest_vec(upper).cross(rest_vec(lower)).normalized()
        self.Fa0 = frame3(rest_vec(upper), n0).transposed()
        self.Fb0 = frame3(rest_vec(lower), n0).transposed()

    def solve(self, S, W, pole, hinge=1.0, soft=0.0):
        """IK. hinge = 1: twist follows the bend plane; 0: swing-only rotations (continuous with a
        locked limb). soft = 1: free limb keeps a little bend near full reach (no elbow snap)."""
        dv = W - S
        d = max(dv.length, 1e-6)
        u = dv / d
        L = self.L
        d_hard = min(d, L * 0.999999)
        d_soft = d
        k0 = 0.90 * L
        if d > k0:
            d_soft = k0 + 0.075 * L * math.tanh((d - k0) / (0.075 * L))
        d = d_hard + (min(d_soft, d_hard) - d_hard) * soft
        d = max(d, abs(self.l1 - self.l2) + 1e-4)
        x = (self.l1 ** 2 - self.l2 ** 2 + d * d) / (2 * d)
        h = math.sqrt(max(self.l1 ** 2 - x * x, 0.0))
        v = pole - u * pole.dot(u)
        if v.length < 1e-6:
            v = self.pole0 - u * self.pole0.dot(u)
        v.normalize()
        K = S + u * x + v * h
        Wend = S + u * d
        n = v.cross(u)
        a, b = K - S, Wend - K
        Du_h = (frame3(a, n) @ self.Fa0).to_quaternion()
        Dl_h = (frame3(b, n) @ self.Fb0).to_quaternion()
        Du_s = rest_vec(self.upper).rotation_difference(a)
        Dl_s = rest_vec(self.lower).rotation_difference(b)
        if hinge >= 1.0:
            return Du_h, Dl_h
        if hinge <= 0.0:
            return Du_s, Dl_s
        return Du_s.slerp(Du_h, hinge), Dl_s.slerp(Dl_h, hinge)


LEG = {"L": Limb("thigh.L", "shin.L"), "R": Limb("thigh.R", "shin.R")}
ARM = {"L": Limb("upper_arm.L", "forearm.L"), "R": Limb("upper_arm.R", "forearm.R")}
SPINE_W = {"spine_1": 0.20, "spine_2": 0.28, "spine_3": 0.30, "spine_4": 0.22}
DZ = Vector((0, 0, 1))
KNEE = {s: REST_T["thigh." + s] - DZ * DROP[s] for s in "LR"}        # locked knees
WRIST0 = {s: REST_T["forearm." + s].copy() for s in "LR"}
# Locked elbows of the planted arms. The rest arms are almost dead straight, where IK is singular
# (a 1 cm change of reach swings the elbow ~8 cm); the stance keeps a slight elbow bend instead:
# the forearm is tilted about the planted wrist toward the natural bend direction.
PREBEND = math.radians(11.0)
ELBOW = {}
for _s in "LR":
    _v = REST_T["upper_arm." + _s] - WRIST0[_s]
    ELBOW[_s] = WRIST0[_s] + Quaternion(_v.cross(ARM[_s].pole0).normalized(), PREBEND) @ _v

# ---------------------------------------------------------------- choreography (tracks)
H = True
W0R = tuple(WRIST0["R"])

HIT = (-0.16, -1.80, 0.88)

TRACKS = {
    # pelvis horizontal offset (m); its height and roll are solved from the locked knees
    "root_d": [(1, (0, 0), H), (5, (0.005, 0.005)), (17, (0.02, 0.035)), (21, (0.025, 0.04), H), (25, (0.0, -0.01)),
               (28, (-0.02, -0.06)), (30, (-0.022, -0.065), H), (34, (-0.018, -0.055), H), (43, (-0.005, -0.015)),
               (55, (0, 0), H)],
    # pelvis pitch, roll (initial guess only), yaw (deg)
    "root_rot": [(1, (0, 0, 0), H), (5, (0, 1, -1)), (17, (-2, 3, -5)), (20, (-2, 3, -6), H), (25, (0, 0, 0)),
                 (28, (2, -2, 6)), (30, (2, -2, 7), H), (34, (2, -2, 5), H), (43, (1, 0, 2)), (55, (0, 0, 0), H)],
    # whole-chest bend (deg: pitch, roll, yaw), distributed over spine_1..4
    "chest": [(1, (0, 0, 0), H), (5, (0, 2, -2)), (17, (-3, 9, -13)), (21, (-3, 10, -15), H), (25, (1, 3, -2)),
              (28, (8, -8, 11)), (30, (9, -9, 12), H), (33, (8, -8, 10), H), (42, (4, -3, 5)), (50, (0, 0, 0)),
              (55, (0, 0, 0), H)],
    # head orientation target in world (deg); head follows it 75 %, the chest 25 %
    "gaze": [(1, (0, 0, 0), H), (6, (-2, 0, 0)), (17, (-10, -3, 4)), (21, (-11, -3, 5), H), (26, (0, 0, 0)),
             (30, (8, 2, -6), H), (33, (6, 2, -5), H), (44, (2, 0, -1)), (52, (0, 0, 0)), (55, (0, 0, 0), H)],
    # right clavicle (deg): + pitch / - yaw = retract, - pitch / + yaw = protract, + roll = shrug
    "clavR": [(1, (0, 0, 0), H), (6, (0, 3, -2)), (17, (8, 18, -12)), (21, (9, 20, -13), H), (25, (2, 10, 2)),
              (28, (-5, -4, 18)), (30, (-6, -5, 20), H), (33, (-5, -4, 16), H), (44, (-2, 0, 5)), (51, (0, 0, 0)),
              (55, (0, 0, 0), H)],
    "clavL": [(1, (0, 0, 0), H), (55, (0, 0, 0), H)],
    # right wrist target (world, m); frames 21..33 are replaced by the strike arc below
    "wristR": [(1, W0R, H), (4, W0R, H), (6, (-0.265, -0.735, 0.315)), (9, (-0.31, -0.67, 0.53)),
               (12, (-0.45, -0.45, 0.85)),
               (16, (-0.60, -0.12, 1.25)), (19, (-0.66, 0.05, 1.40)), (21, (-0.68, 0.10, 1.42), H),
               (33, HIT, H), (39, (-0.34, -1.25, 0.62)), (44, (-0.28, -0.78, 0.42)),
               (48, W0R, H), (55, W0R, H)],
    # right elbow pole direction (used in proportion to hb)
    "poleR": [(1, (-0.6, 0.6, 0.2), H), (12, (-0.5, 0.8, 0.2)), (19, (-0.3, 0.9, 0.35)), (21, (-0.3, 0.9, 0.35), H),
              (25, (-0.7, 0.5, 0.1)), (28, (-0.6, 0.2, -0.75)), (33, (-0.5, 0.2, -0.8), H), (41, (-0.6, 0.6, -0.4)),
              (55, (-0.6, 0.6, 0.2), H)],
    # 0 = right hand planted-style (rest orientation, swing-only arm), 1 = free hand following the forearm
    "hb": [(1, 0.0, H), (4, 0.0, H), (12, 1.0, H), (41, 1.0, H), (47, 0.0, H), (55, 0.0, H)],
    # direction of the striking hand (world) and how much it overrides "follow the forearm"
    "handdir": [(1, (0, -0.3, -0.95), H), (10, (0, -0.4, -0.9)), (17, (0.15, -0.75, -0.65)),
                (21, (0.15, -0.75, -0.65), H), (25, (0.2, -0.9, -0.35)), (29, (0.15, -0.95, -0.25)),
                (33, (0.15, -0.95, -0.25), H), (40, (0.05, -0.5, -0.85)), (55, (0, -0.3, -0.95), H)],
    "hdw": [(1, 0.0, H), (7, 0.0, H), (15, 1.0, H), (35, 1.0, H), (44, 0.0, H), (55, 0.0, H)],
    # extra wrist / finger bend of the striking hand (deg)
    "wristQ": [(1, (0, 0, 0), H), (55, (0, 0, 0), H)],
    "fingQ": [(1, (0, 0, 0), H), (55, (0, 0, 0), H)],
}

# strike: cubic Bezier for the right wrist, arc-length progress per frame (late speed peak, short
# follow-through past the hit point, settle back)
STRIKE_BEZ = [Vector((-0.68, 0.10, 1.42)), Vector((-0.70, -0.45, 1.50)), Vector((-0.35, -1.35, 1.15)),
              Vector(HIT)]
STRIKE_S = {21: 0.0, 22: 0.02, 23: 0.07, 24: 0.16, 25: 0.30, 26: 0.49, 27: 0.70, 28: 0.87, 29: 0.97, 30: 1.0,
            31: 1.008, 32: 1.006, 33: 1.0}


def bez(P, s):
    t = 1 - s
    return P[0] * t ** 3 + P[1] * (3 * t * t * s) + P[2] * (3 * t * s * s) + P[3] * s ** 3


def _arc_table(P, n=400):
    pts = [bez(P, i / n) for i in range(n + 1)]
    acc = [0.0]
    for i in range(1, n + 1):
        acc.append(acc[-1] + (pts[i] - pts[i - 1]).length)
    return acc


BEZ_ACC = _arc_table(STRIKE_BEZ)
BEZ_LEN = BEZ_ACC[-1]


def strike_point(p):
    """Point at arc-length fraction p of the strike curve (p > 1 continues along the end tangent)."""
    if p >= 1.0:
        tang = (STRIKE_BEZ[3] - STRIKE_BEZ[2]).normalized()
        return STRIKE_BEZ[3] + tang * ((p - 1.0) * BEZ_LEN)
    target = max(p, 0.0) * BEZ_LEN
    lo, hi = 0, len(BEZ_ACC) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if BEZ_ACC[mid] < target:
            lo = mid
        else:
            hi = mid
    seg = BEZ_ACC[hi] - BEZ_ACC[lo]
    t = (lo + ((target - BEZ_ACC[lo]) / seg if seg > 0 else 0.0)) / (len(BEZ_ACC) - 1)
    return bez(STRIKE_BEZ, t)


def ev(keys, f):
    fr = [k[0] for k in keys]
    vals = [tuple(k[1]) if isinstance(k[1], (tuple, list, Vector)) else (k[1],) for k in keys]
    hold = [len(k) > 2 and k[2] for k in keys]
    n = len(keys)
    if f <= fr[0]:
        return vals[0]
    if f >= fr[-1]:
        return vals[-1]
    i = max(j for j in range(n - 1) if fr[j] <= f)

    def tang(j):
        if hold[j] or j == 0 or j == n - 1:
            return [0.0] * len(vals[j])
        dt = fr[j + 1] - fr[j - 1]
        return [(vals[j + 1][c] - vals[j - 1][c]) / dt for c in range(len(vals[j]))]

    h = fr[i + 1] - fr[i]
    t = (f - fr[i]) / h
    m0, m1 = tang(i), tang(i + 1)
    h00 = 2 * t ** 3 - 3 * t ** 2 + 1
    h10 = t ** 3 - 2 * t ** 2 + t
    h01 = -2 * t ** 3 + 3 * t ** 2
    h11 = t ** 3 - t ** 2
    return tuple(h00 * vals[i][c] + h10 * h * m0[c] + h01 * vals[i + 1][c] + h11 * h * m1[c]
                 for c in range(len(vals[i])))


FRAMES = list(range(1, F_END + 1))


def smooth_cyclic(seq):
    """Binomial [1 4 6 4 1] filter over the loop (seq[-1] == seq[0]); removes acceleration steps at keys."""
    n = len(seq) - 1
    base = seq[:-1]
    out = []
    for i in range(n):
        acc = [0.0] * len(base[i])
        for k, wk in zip(range(-2, 3), (1, 4, 6, 4, 1)):
            v = base[(i + k) % n]
            for c in range(len(acc)):
                acc[c] += wk * v[c]
        out.append(tuple(a / 16.0 for a in acc))
    return out + [out[0]]


RAW = {k: [ev(v, f) for f in FRAMES] for k, v in TRACKS.items()}
for _i, _f in enumerate(FRAMES):
    if _f in STRIKE_S:
        RAW["wristR"][_i] = tuple(strike_point(STRIKE_S[_f]))
PLANTED_R = [(Vector(w) - WRIST0["R"]).length < 1e-6 for w in RAW["wristR"]]
SM = {k: smooth_cyclic(v) for k, v in RAW.items()}
for _i in range(len(FRAMES)):
    if PLANTED_R[_i]:
        SM["wristR"][_i] = W0R
        SM["hb"][_i] = (0.0,)


def params(f):
    p = {k: v[f - 1] for k, v in SM.items()}
    return {
        "root_d": p["root_d"], "root_rot": p["root_rot"], "chest": p["chest"],
        "gaze": E(*p["gaze"]), "clavR": E(*p["clavR"]), "clavL": E(*p["clavL"]),
        "wristR": Vector(p["wristR"]), "poleR": Vector(p["poleR"]), "hb": p["hb"][0],
        "handdir": Vector(p["handdir"]), "hdw": p["hdw"][0], "planted_R": PLANTED_R[f - 1],
        "wristQ": E(*p["wristQ"]), "fingQ": E(*p["fingQ"]),
    }


# ---------------------------------------------------------------- pose solver
def child_head(Hd, D, name):
    par = PARENT[name]
    return Hd[par] + D[par] @ (REST_H[name] - REST_H[par])


def hip_pos(Hd, D, side):
    return Hd["root"] + D["root"] @ (REST_H["thigh." + side] - REST_H["root"])


def shoulder_pos(Hd, D, side):
    c = "clavicle." + side
    return Hd[c] + D[c] @ (REST_H["upper_arm." + side] - REST_H[c])


def root_pose(P):
    """Pelvis with height and roll solved so both hips stay at thigh length from the locked knees."""
    dx, dy = P["root_d"]
    pitch, roll0, yaw = P["root_rot"]
    x = [-(DROP["L"] + DROP["R"]) * 0.5, math.radians(roll0)]

    def build(x):
        q = Euler((math.radians(pitch), x[1], math.radians(yaw)), 'XYZ').to_quaternion()
        hd = REST_H["root"] + Vector((dx, dy, x[0]))
        return q, hd

    def resid(x):
        q, hd = build(x)
        r = []
        for s in "LR":
            hip = hd + q @ (REST_H["thigh." + s] - REST_H["root"])
            r.append((hip - KNEE[s]).length - LEG[s].l1)
        return r

    # (mathutils is single precision: finite differences need a coarse step)
    for _ in range(40):
        r = resid(x)
        if abs(r[0]) + abs(r[1]) < 2e-6:
            break
        eps = 1e-3
        J = []
        for k in range(2):
            xp = list(x)
            xp[k] += eps
            rp = resid(xp)
            J.append([(rp[0] - r[0]) / eps, (rp[1] - r[1]) / eps])
        # J[k][i] = d r_i / d x_k
        a, b, c, d = J[0][0], J[1][0], J[0][1], J[1][1]
        det = a * d - b * c
        if abs(det) < 1e-12:
            break
        dx0 = (r[0] * d - b * r[1]) / det
        dx1 = (a * r[1] - c * r[0]) / det
        x = [x[0] - dx0, x[1] - dx1]
    q, hd = build(x)
    return q, hd, max(abs(v) for v in resid(x))


def fk_body(P):
    D, Hd = {}, {}
    D["root"], Hd["root"], err = root_pose(P)
    c = P["chest"]
    for s in ("spine_1", "spine_2", "spine_3", "spine_4"):
        w = SPINE_W[s]
        Hd[s] = child_head(Hd, D, s)
        D[s] = D[PARENT[s]] @ E(c[0] * w, c[1] * w, c[2] * w)
    D["head"] = D["spine_4"].slerp(P["gaze"], 0.75)
    Hd["neck"] = child_head(Hd, D, "neck")
    D["neck"] = D["spine_4"].slerp(D["head"], 0.5)
    Hd["head"] = child_head(Hd, D, "head")
    for cl in ("clavicle.L", "clavicle.R"):
        Hd[cl] = child_head(Hd, D, cl)
    D["clavicle.R"] = D["spine_4"] @ P["clavR"]
    D["clavicle.L"] = D["spine_4"] @ P["clavL"]
    return D, Hd, err


def clav_fix(Hd, D, side):
    """Rotate the clavicle so the shoulder lies exactly one upper-arm length from the locked elbow."""
    c = "clavicle." + side
    C, El, l1 = Hd[c], ELBOW[side], ARM[side].l1
    off = REST_H["upper_arm." + side] - REST_H[c]
    D0 = D[c]
    S = C + D0 @ off
    axis = (S - C).cross(El - C)
    if axis.length < 1e-9:
        return 0.0, 0.0
    axis.normalize()

    def g(a):
        return (C + (Quaternion(axis, a) @ D0) @ off - El).length - l1

    # root closest to zero within +-30 deg; otherwise the closest approach (both vary continuously)
    angs = [math.radians(x) for x in range(-30, 31, 2)]
    vals = [g(a) for a in angs]
    roots = []
    for i in range(len(angs) - 1):
        if vals[i] == 0.0 or vals[i] * vals[i + 1] < 0:
            lo, hi, glo = angs[i], angs[i + 1], vals[i]
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                gm = g(mid)
                if (gm > 0) == (glo > 0):
                    lo, glo = mid, gm
                else:
                    hi = mid
            roots.append(0.5 * (lo + hi))
    if roots:
        a = min(roots, key=abs)
        return a, abs(g(a))
    i = min(range(len(angs)), key=lambda k: abs(vals[k]))
    lo, hi = angs[max(i - 1, 0)], angs[min(i + 1, len(angs) - 1)]
    for _ in range(40):
        m1, m2 = lo + (hi - lo) / 3, hi - (hi - lo) / 3
        if abs(g(m1)) < abs(g(m2)):
            hi = m2
        else:
            lo = m1
    a = 0.5 * (lo + hi)
    return a, abs(g(a))


STATS = {}


def solve_pose(f):
    P = params(f)
    D, Hd, err_root = fk_body(P)
    hb = P["hb"]
    planted_R = P["planted_R"]
    stats = {"root": err_root}

    # clavicles: left always load-bearing; right blends out while the hand is off the ground
    for side, w in (("L", 1.0), ("R", 1.0 if planted_R else 1.0 - hb)):
        a, e = clav_fix(Hd, D, side)
        c = "clavicle." + side
        if w > 0:
            S = Hd[c] + D[c] @ (REST_H["upper_arm." + side] - REST_H[c])
            axis = (S - Hd[c]).cross(ELBOW[side] - Hd[c]).normalized()
            D[c] = Quaternion(axis, a * w) @ D[c]
        stats["clav" + side] = (math.degrees(a * w), e if w >= 1 else 0.0)

    # arms
    for side in "LR":
        ua, fa = "upper_arm." + side, "forearm." + side
        Hd[ua] = shoulder_pos(Hd, D, side)
        S = Hd[ua]
        planted = side == "L" or planted_R
        W = WRIST0[side] if planted else P["wristR"]
        u = (W - S).normalized()
        pa = ELBOW[side] - S
        pa = (pa - u * pa.dot(u)).normalized()
        if planted:
            # elbow lands on the locked elbow when the clavicle fix succeeded; otherwise it bends a bit
            D[ua], D[fa] = ARM[side].solve(S, W, pa, hinge=0.0, soft=0.0)
        else:
            # rest pole carried by the clavicle (the locked-elbow direction degenerates once the
            # wrist rises along the shoulder-elbow line)
            pole = (D["clavicle." + side] @ ARM[side].pole0) * (1.0 - hb) + P["poleR"].normalized() * hb
            D[ua], D[fa] = ARM[side].solve(S, W, pole, hinge=0.0, soft=hb)
        Hd[fa] = child_head(Hd, D, fa)
        Hd["hand." + side] = child_head(Hd, D, "hand." + side)
    D["hand.L"] = IDQ.copy()
    D["fingers.L"] = IDQ.copy()
    aligned = D["forearm.R"] @ P["wristQ"]
    hw = P["hdw"]
    if hw > 1e-6 and not planted_R:
        cur = aligned @ rest_vec("hand.R").normalized()
        tgt = cur.lerp(P["handdir"].normalized(), hw)
        aligned = cur.rotation_difference(tgt) @ aligned
    D["hand.R"] = IDQ.slerp(aligned, 0.0 if planted_R else hb)
    D["fingers.R"] = D["hand.R"] @ P["fingQ"]
    for side in "LR":
        Hd["fingers." + side] = child_head(Hd, D, "fingers." + side)

    # legs: shins, feet and toes keep their (lowered) world transform, thighs swing about the knee
    for side in "LR":
        th, sh = "thigh." + side, "shin." + side
        Hd[th] = child_head(Hd, D, th)
        D[th] = rest_vec(th).rotation_difference(KNEE[side] - Hd[th])
        D[sh] = IDQ.copy()
        Hd[sh] = child_head(Hd, D, sh)
        for b in ("foot." + side, "toe." + side):
            D[b] = IDQ.copy()
            Hd[b] = child_head(Hd, D, b)
    STATS[f] = stats
    return D, Hd


def to_basis(D, Hd):
    out = {}
    for b in BONES:
        Rr = REST_Q[b]
        par = PARENT[b]
        Dp = D[par] if par else IDQ
        q = Rr.inverted() @ Dp.inverted() @ D[b] @ Rr
        q.normalize()
        loc = Rr.inverted() @ (Hd[b] - REST_H[b]) if par is None else None
        out[b] = (q, loc)
    return out


# ---------------------------------------------------------------- build the action
scene = bpy.context.scene
scene.render.fps = 24
scene.render.fps_base = 1.0

for pb in rig.pose.bones:
    pb.rotation_mode = 'QUATERNION'
    pb.location = (0, 0, 0)
    pb.rotation_quaternion = (1, 0, 0, 0)
    pb.scale = (1, 1, 1)

old = bpy.data.actions.get(ACTION_NAME)
if old is not None:
    bpy.data.actions.remove(old)
act = bpy.data.actions.new(ACTION_NAME)
if rig.animation_data is None:
    rig.animation_data_create()
rig.animation_data.action = act

frames = list(range(1, F_END + 1))
QS = {b: [] for b in BONES}
LS = []
POSES = {}
for f in frames:
    D, Hd = solve_pose(f)
    POSES[f] = (D, Hd)
    B = to_basis(D, Hd)
    for b in BONES:
        q = B[b][0]
        if QS[b] and QS[b][-1].dot(q) < 0:
            q = -q
        QS[b].append(q)
    LS.append(B["root"][1])

# exact loop closure: last frame == first frame
for b in BONES:
    QS[b][-1] = QS[b][0].copy()
LS[-1] = LS[0].copy()


def put_curve(path, idx, group, values):
    fc = act.fcurves.new(data_path=path, index=idx, action_group=group)
    fc.keyframe_points.add(len(frames))
    co = []
    for f, v in zip(frames, values):
        co += [float(f), float(v)]
    fc.keyframe_points.foreach_set("co", co)
    for kp in fc.keyframe_points:
        kp.interpolation = 'LINEAR'
    fc.update()


for b in BONES:
    path = 'pose.bones["%s"].rotation_quaternion' % b
    for i in range(4):
        put_curve(path, i, b, [q[i] for q in QS[b]])
for i in range(3):
    put_curve('pose.bones["root"].location', i, "root", [l[i] for l in LS])

act.use_frame_range = True
act.frame_start = 1
act.frame_end = F_END
act["speed_mps"] = 0.0
scene.frame_start = 1
scene.frame_end = N
scene.frame_set(1)
