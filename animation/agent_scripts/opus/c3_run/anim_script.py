"""Centaur `run` cycle: transverse gallop (right lead) with a short gathered suspension.

    blender -b rig.blend -P anim_script.py

Builds ONE action named "run" on armature `rig`, in place, looping over frames 1..N (frame 1+N == frame 1).
Every pose is solved analytically here (FK + 2-bone IK per leg, hooves locked to the ground while in stance)
and written straight into pose-bone quaternion/location keyframes, so nothing needs baking.

The pose maths is plain Python so the same code can be run offline (python3 anim_script.py --offline dump.json)
to check reach, foot locking and clearance without Blender.
"""
import math
import sys
import json

try:
    import bpy
except ImportError:  # offline check mode
    bpy = None

ACTION_NAME = "run"
N = 16                    # frames per cycle (0.667 s @ 24 fps -> 1.5 strides / s)
FPS = 24
SPEED = 3.6             # m/s, harness moves the object forward (-Y) at this speed
T_SEC = N / FPS
STRIDE = SPEED * T_SEC    # metres travelled per cycle

TAU = 2.0 * math.pi
D2R = math.pi / 180.0

# ------------------------------------------------------------------------------------------------ vector maths
def vadd(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def vsub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def vmul(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def vdot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def vcross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def vlen(a): return math.sqrt(vdot(a, a))
def vnorm(a):
    l = vlen(a)
    return (a[0] / l, a[1] / l, a[2] / l) if l > 1e-12 else (0.0, 0.0, 0.0)

def mmul(A, B):
    return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)) for i in range(3))
def mvec(A, v):
    return (A[0][0] * v[0] + A[0][1] * v[1] + A[0][2] * v[2],
            A[1][0] * v[0] + A[1][1] * v[1] + A[1][2] * v[2],
            A[2][0] * v[0] + A[2][1] * v[1] + A[2][2] * v[2])
def mT(A):
    return tuple(tuple(A[j][i] for j in range(3)) for i in range(3))
def col(A, j): return (A[0][j], A[1][j], A[2][j])

IDENT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

def rot_axis(axis, ang):
    x, y, z = vnorm(axis)
    c, s = math.cos(ang), math.sin(ang)
    C = 1.0 - c
    return ((c + x * x * C, x * y * C - z * s, x * z * C + y * s),
            (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
            (z * x * C - y * s, z * y * C + x * s, c + z * z * C))

def rot_x(ang): return rot_axis((1.0, 0.0, 0.0), ang)   # + = nose down / backward-pointing parts go up
def rot_z(ang): return rot_axis((0.0, 0.0, 1.0), ang)

def rot_between(a, b):
    a = vnorm(a); b = vnorm(b)
    ax = vcross(a, b)
    s = vlen(ax)
    c = vdot(a, b)
    if s < 1e-9:
        return IDENT
    return rot_axis(ax, math.atan2(s, c))

def quat_from_mat(R):
    tr = R[0][0] + R[1][1] + R[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2][1] - R[1][2]) / s
        y = (R[0][2] - R[2][0]) / s
        z = (R[1][0] - R[0][1]) / s
    elif R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        s = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2.0
        w = (R[2][1] - R[1][2]) / s
        x = 0.25 * s
        y = (R[0][1] + R[1][0]) / s
        z = (R[0][2] + R[2][0]) / s
    elif R[1][1] > R[2][2]:
        s = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2.0
        w = (R[0][2] - R[2][0]) / s
        x = (R[0][1] + R[1][0]) / s
        y = 0.25 * s
        z = (R[1][2] + R[2][1]) / s
    else:
        s = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2.0
        w = (R[1][0] - R[0][1]) / s
        x = (R[0][2] + R[2][0]) / s
        y = (R[1][2] + R[2][1]) / s
        z = 0.25 * s
    n = math.sqrt(w * w + x * x + y * y + z * z)
    q = (w / n, x / n, y / n, z / n)
    return q if q[0] >= 0.0 else (-q[0], -q[1], -q[2], -q[3])

# ------------------------------------------------------------------------------------------------ curve helpers
def wrap(x): return x - math.floor(x)

def smoothstep(x):
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)

def periodic_curve(keys, t):
    """Periodic cubic Hermite through keys [(x, y) or (x, y, slope)], x in [0,1). Catmull-Rom slopes by default."""
    t = wrap(t)
    n = len(keys)
    xs = [k[0] for k in keys]
    ys = [k[1] for k in keys]
    def slope(i):
        k = keys[i % n]
        if len(k) > 2 and k[2] is not None:
            return k[2]
        xp = xs[(i - 1) % n] - (1.0 if i - 1 < 0 else 0.0)
        xn = xs[(i + 1) % n] + (1.0 if i + 1 >= n else 0.0)
        return (ys[(i + 1) % n] - ys[(i - 1) % n]) / (xn - xp)
    i = n - 1
    for j in range(n):
        if xs[j] > t:
            i = j - 1
            break
    x0 = xs[i % n] - (1.0 if i < 0 else 0.0)
    x1 = xs[(i + 1) % n] + (1.0 if i + 1 >= n else 0.0)
    if i < 0:
        i = n - 1
    w = x1 - x0
    u = (t - x0) / w
    m0 = slope(i) * w
    m1 = slope(i + 1) * w
    y0 = ys[i % n]
    y1 = ys[(i + 1) % n]
    u2 = u * u
    u3 = u2 * u
    return ((2 * u3 - 3 * u2 + 1) * y0 + (u3 - 2 * u2 + u) * m0 + (-2 * u3 + 3 * u2) * y1 + (u3 - u2) * m1)

def wave(t, amp, peak):
    """cosine wave with given amplitude, maximum at phase `peak`."""
    return amp * math.cos(TAU * (t - peak))

# ------------------------------------------------------------------------------------------------ rig data
def load_rig_bpy():
    rig = bpy.data.objects["rig"]
    bones = {}
    order = []
    for b in rig.data.bones:
        m = b.matrix_local
        bones[b.name] = dict(
            parent=b.parent.name if b.parent else None,
            R=tuple(tuple(m[i][j] for j in range(3)) for i in range(3)),
            h=tuple(b.head_local), t=tuple(b.tail_local), length=b.length)
        order.append(b.name)
    return bones, order

def load_rig_dump(path):
    d = json.load(open(path))
    bones = {}
    for name, b in d["bones"].items():
        m = b["ml"]
        bones[name] = dict(parent=b["parent"], R=tuple(tuple(m[i][j] for j in range(3)) for i in range(3)),
                           h=tuple(b["head"]), t=tuple(b["tail"]), length=b["length"])
    return bones, d["bone_order"]

def depth_sorted(bones, order):
    def depth(n):
        k = 0
        while bones[n]["parent"]:
            n = bones[n]["parent"]
            k += 1
        return k
    return sorted(order, key=lambda n: (depth(n), order.index(n)))

# ------------------------------------------------------------------------------------------------ gait design
# Transverse gallop, right lead: HL, HR, FL, FR, then gathered suspension.
# Touch-downs sit exactly on frames and each stance spans 5 frames (df * N > 4), the hoof flat and still.
DF = 0.34
LEGS = {
    "HL": dict(chain=["hind_thigh.L", "hind_shin.L", "hind_cannon.L", "hind_hoof.L", "hind_toe.L"],
               kind="hind", td=0.0 / N, df=DF, tip_y=0.569),
    "HR": dict(chain=["hind_thigh.R", "hind_shin.R", "hind_cannon.R", "hind_hoof.R", "hind_toe.R"],
               kind="hind", td=1.0 / N, df=DF, tip_y=0.050),
    "FL": dict(chain=["fore_upper.L", "fore_lower.L", "fore_cannon.L", "fore_hoof.L", "fore_toe.L"],
               kind="fore", td=6.0 / N, df=DF, tip_y=-0.820),
    "FR": dict(chain=["fore_upper.R", "fore_lower.R", "fore_cannon.R", "fore_hoof.R", "fore_toe.R"],
               kind="fore", td=7.0 / N, df=DF, tip_y=-0.819),
}
# tip_y: front edge of the hoof sole at rest (pivot of the hoof's heel-up roll, from the mesh)

KIND = {
    # centre: stance centre of the fetlock relative to the shoulder/hip joint (Y, + = behind)
    # delta: cannon angle vs. the hip->fetlock line in stance (+ = fetlock swings back)
    # hint: side the middle joint bulges to (fore: elbow back, hind: stifle forward)
    # lift / lift_a / lift_b: height of the hoof tip in swing, h ~ s^a (1-s)^b (a, b > 1: soft lift-off / landing)
    # rho, fold: curves over the swing (s = 0 lift-off .. 1 touch-down)
    #   rho  = hoof pitch, deg, + = heel up / hoof folding back (rolls about the sole's front edge)
    #   fold = extra cannon angle vs. the hip->fetlock line, deg, + = fetlock swings back
    "fore": dict(centre=-0.09, delta=-4.0 * D2R, hint=(0.0, 1.0, 0.0), lift=0.30, lift_a=2.0, lift_b=1.7,
                 prog_k=0.3, swing_dx=-0.04,
                 rho=[(0.0, 0.0, 0.0), (0.22, 24.0), (0.44, 95.0), (0.68, 48.0), (0.88, 5.0), (1.0, 0.0, 0.0)],
                 fold=[(0.0, 0.0, 0.0), (0.18, 14.0), (0.40, 32.0), (0.62, 22.0), (0.86, 3.0), (1.0, 0.0, 0.0)]),
    "hind": dict(centre=0.13, delta=-15.0 * D2R, hint=(0.0, -1.0, 0.0), lift=0.19, lift_a=2.0, lift_b=1.6,
                 prog_k=0.3, swing_dx=0.07,
                 rho=[(0.0, 0.0, 0.0), (0.22, 22.0), (0.42, 48.0), (0.68, 18.0), (0.88, 3.0), (1.0, 0.0, 0.0)],
                 fold=[(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)],
                 # absolute cannon pitch in mid-swing (deg from vertical, + = fetlock behind the hock)
                 cannon_abs=[(0.0, 10.0), (0.35, -15.0), (0.62, -40.0), (0.85, -38.0), (1.0, -30.0)]),
}

def curve01(keys, s):
    """cubic Hermite through keys [(s, y) or (s, y, slope)] on [0, 1], Catmull-Rom slopes by default."""
    s = min(1.0, max(0.0, s))
    n = len(keys)
    def slope(i):
        k = keys[i]
        if len(k) > 2 and k[2] is not None:
            return k[2]
        a, b = keys[max(i - 1, 0)], keys[min(i + 1, n - 1)]
        return (b[1] - a[1]) / (b[0] - a[0])
    i = 0
    while i < n - 2 and s > keys[i + 1][0]:
        i += 1
    x0, y0 = keys[i][0], keys[i][1]
    x1, y1 = keys[i + 1][0], keys[i + 1][1]
    w = x1 - x0
    u = (s - x0) / w
    m0, m1 = slope(i) * w, slope(i + 1) * w
    u2, u3 = u * u, u * u * u
    return (2 * u3 - 3 * u2 + 1) * y0 + (u3 - 2 * u2 + u) * m0 + (-2 * u3 + 3 * u2) * y1 + (u3 - u2) * m1

LIFT_HOLD = 0.06   # first part of the swing: the hoof only rises (no forward travel while it is near the ground)

def swing_progress(s, kappa=0.0):
    """world-frame forward progress of a swinging hoof, 0..1 with zero speed at both ends.
    kappa > 0 gets the hoof moving sooner after lift-off (clears the way for the hind hoof)."""
    s = min(1.0, max(0.0, (s - LIFT_HOLD) / (1.0 - LIFT_HOLD)))
    return smoothstep(s + kappa * s * (1.0 - s) ** 2)

def swing_height(s, lift, a, b):
    s = min(1.0, max(0.0, s))
    pk = a / (a + b)
    return lift * (s ** a) * ((1.0 - s) ** b) / ((pk ** a) * ((1.0 - pk) ** b))

# body planner: hip / shoulder heights follow the planted legs (vaulting over them), bridged while that pair
# swings, then low-passed so the trunk moves smoothly
BODY = dict(reach=0.93,            # planted leg length as a fraction of hip->fetlock chain length
            reach_max=0.965,       # hard ceiling for the smoothed curve
            bump_hind=0.035,       # hindquarters rise while the hind pair swings
            bump_fore=0.030,       # forehand rises while the fore pair swings (gathered suspension)
            harmonics=4,
            flex=2.5 * D2R, flex_peak=0.55)

class Fourier:
    def __init__(self, samples, k):
        m = len(samples)
        self.c = []
        for h in range(k + 1):
            re = sum(v * math.cos(TAU * h * i / m) for i, v in enumerate(samples)) * (2.0 / m)
            im = sum(v * math.sin(TAU * h * i / m) for i, v in enumerate(samples)) * (2.0 / m)
            self.c.append((re * (0.5 if h == 0 else 1.0), im))
    def __call__(self, t):
        return sum(re * math.cos(TAU * h * t) + im * math.sin(TAU * h * t) for h, (re, im) in enumerate(self.c))

# ------------------------------------------------------------------------------------------------ solver
class Solver:
    def __init__(self, bones, order):
        self.B = bones
        self.order = depth_sorted(bones, order)
        self.leg_of = {}
        for key, leg in LEGS.items():
            for i, n in enumerate(leg["chain"]):
                self.leg_of[n] = (key, i)
            ch = [bones[n] for n in leg["chain"]]
            leg["lens"] = [c["length"] for c in ch]
            F = ch[2]["t"]                                  # fetlock = cannon tail
            P = (ch[4]["h"][0], leg["tip_y"], 0.0)          # front of the sole
            leg["F_rest"] = F
            leg["P_rest"] = P
            leg["FP"] = vsub(F, P)
            hip = ch[0]["h"]
            k = KIND[leg["kind"]]
            fet_mid = hip[1] + k["centre"]
            leg["tip_mid"] = fet_mid - (F[1] - P[1])
            leg["L"] = SPEED * T_SEC * leg["df"]
            leg["side"] = 1.0 if hip[0] > 0 else -1.0
        self.diag = []
        self.plan_body()

    # ---- body planner
    def plan_body(self):
        root = [n for n in self.order if self.B[n]["parent"] is None][0]
        p0 = self.B[root]["h"]
        rel = {key: vsub(self.B[leg["chain"][0]]["h"], p0) for key, leg in LEGS.items()}
        chain_len = {key: sum(leg["lens"][:3]) for key, leg in LEGS.items()}
        ry_f = sum(rel[k][1] for k in ("FL", "FR")) / 2.0; rz_f = sum(rel[k][2] for k in ("FL", "FR")) / 2.0
        ry_h = sum(rel[k][1] for k in ("HL", "HR")) / 2.0; rz_h = sum(rel[k][2] for k in ("HL", "HR")) / 2.0
        M = 8 * N
        ts = [i / M for i in range(M)]
        target = {"hind": [None] * M, "fore": [None] * M}
        pitch = [0.0] * M
        for it in range(3):
            for i, t in enumerate(ts):
                for kind in ("hind", "fore"):
                    best = None
                    for key, leg in LEGS.items():
                        if leg["kind"] != kind:
                            continue
                        P, F, Rr, fold, stance = self.foot_target(leg, t)
                        if not stance:
                            continue
                        r = rel[key]
                        jy = p0[1] + r[1] * math.cos(pitch[i]) - r[2] * math.sin(pitch[i])
                        zz = []
                        for frac in (BODY["reach"], BODY["reach_max"]):
                            reach = frac * chain_len[key]
                            dd = reach * reach - (F[1] - jy) ** 2 - (F[0] - r[0]) ** 2
                            zz.append(F[2] + math.sqrt(max(dd, 0.0)))
                        best = zz if best is None else [min(best[0], zz[0]), min(best[1], zz[1])]
                    target[kind][i] = best
            curves = {}
            for kind in ("hind", "fore"):
                vals = [v[0] if v else None for v in target[kind]]
                vmax = [v[1] if v else None for v in target[kind]]
                bump = BODY["bump_" + kind]
                # bridge the swing gap of this pair (cosine blend + rise)
                i0 = next(i for i in range(M) if vals[i] is not None and vals[i - 1] is None)
                filled = [None] * M
                j = 0
                while j < M:
                    i = (i0 + j) % M
                    if vals[i] is not None:
                        filled[i] = vals[i]
                        j += 1
                        continue
                    a = (i - 1) % M
                    n_gap = 0
                    while vals[(i + n_gap) % M] is None:
                        n_gap += 1
                    b = (i + n_gap) % M
                    for g in range(n_gap):
                        u = (g + 1) / (n_gap + 1)
                        w = 0.5 - 0.5 * math.cos(math.pi * u)
                        filled[(i + g) % M] = vals[a] * (1 - w) + vals[b] * w + bump * math.sin(math.pi * u)
                    j += n_gap
                f = Fourier(filled, BODY["harmonics"])
                # never so high that a planted leg would have to over-stretch
                over = max(f(ts[i]) - vmax[i] for i in range(M) if vmax[i] is not None)
                f.c[0] = (f.c[0][0] - max(over, 0.0), f.c[0][1])
                curves[kind] = f
            self.z_hip, self.z_sh = curves["hind"], curves["fore"]
            for i, t in enumerate(ts):
                pitch[i] = self.solve_trunk(t, ry_f, rz_f, ry_h, rz_h)[1]
        self.trunk_rel = (ry_f, rz_f, ry_h, rz_h)
        self.p0 = p0

    def solve_trunk(self, t, ry_f, rz_f, ry_h, rz_h):
        """pelvis-head height and pitch putting hips at z_hip(t) and shoulders at z_sh(t) (rigid trunk)."""
        zh, zs = self.z_hip(t), self.z_sh(t)
        th = 0.0
        for _ in range(8):
            # zs - zh = (ry_f - ry_h) sin th + (rz_f - rz_h) cos th
            s = (zs - zh - (rz_f - rz_h) * math.cos(th)) / (ry_f - ry_h)
            th = math.asin(max(-0.5, min(0.5, s)))
        zp = zh - ry_h * math.sin(th) - rz_h * math.cos(th)
        return zp, th

    def body_curves(self, t):
        zp, th = self.solve_trunk(t, *self.trunk_rel)
        flex = BODY["flex"] * math.cos(TAU * (t - BODY["flex_peak"]))
        return zp, th, flex

    # ---- helpers
    def follow(self, name, Rp, Pp):
        b = self.B[name]
        par = b["parent"]
        pb = self.B[par]
        rel = mmul(Rp[par], mT(pb["R"]))
        R0 = mmul(rel, b["R"])
        head = vadd(Pp[par], mvec(rel, vsub(b["h"], pb["h"])))
        return R0, head

    def lateral(self, name, Rp):
        """object-space direction of the rest +X axis carried by bone `name`'s current rotation."""
        return mvec(mmul(Rp[name], mT(self.B[name]["R"])), (1.0, 0.0, 0.0))

    # ---- foot
    def foot_target(self, leg, t):
        k = KIND[leg["kind"]]
        df = leg["df"]
        phi = wrap(t - leg["td"])
        L = leg["L"]
        x = leg["P_rest"][0]
        rho = fold = 0.0
        if phi < df:
            y = leg["tip_mid"] - 0.5 * L + SPEED * T_SEC * phi
            z = 0.0
        else:
            s = (phi - df) / (1.0 - df)
            y = leg["tip_mid"] + 0.5 * L - STRIDE * swing_progress(s, k["prog_k"]) + SPEED * T_SEC * (phi - df)
            z = swing_height(s, k["lift"], k["lift_a"], k["lift_b"])
            x += leg["side"] * k["swing_dx"] * math.sin(math.pi * s) ** 2
            rho = curve01(k["rho"], s) * D2R
            fold = curve01(k["fold"], s) * D2R
        P = (x, y, z)
        Rr = rot_x(rho)
        F = vadd(P, mvec(Rr, leg["FP"]))
        return P, F, Rr, fold, phi < df

    def solve_leg(self, key, Rp, Pp):
        leg = LEGS[key]
        k = KIND[leg["kind"]]
        c1, c2, c3, c4, c5 = leg["chain"]
        a, b, c = leg["lens"][0], leg["lens"][1], leg["lens"][2]
        P, F, Rr, fold, stance = self.foot_target(leg, self.t)
        par = self.B[c1]["parent"]
        R0_1, H = self.follow(c1, Rp, Pp)
        # cannon direction: hip->fetlock line rotated about the lateral axis
        u = vnorm(vsub(F, H))
        dir_c = mvec(rot_x(k["delta"] + fold), u)
        if k.get("cannon_abs") and not stance:
            # mid-swing: blend toward an absolute cannon pitch (keeps the hock behind the hip)
            s = (wrap(self.t - leg["td"]) - leg["df"]) / (1.0 - leg["df"])
            w = math.sin(math.pi * s) ** 2
            ang_rel = math.atan2(dir_c[1], -dir_c[2])
            ang = (1.0 - w) * ang_rel + w * curve01(k["cannon_abs"], s) * D2R
            dir_c = (dir_c[0], math.sin(ang) * math.hypot(dir_c[1], dir_c[2]),
                     -math.cos(ang) * math.hypot(dir_c[1], dir_c[2]))
        K = vsub(F, vmul(dir_c, c))
        # keep the knee/hock point reachable by re-aiming the cannon (keeps the fetlock exact)
        dK = vlen(vsub(K, H))
        rmax, rmin = 0.97 * (a + b), abs(a - b) + 0.04
        if dK > rmax or dK < rmin:
            r = rmax if dK > rmax else rmin
            e = vsub(F, H)
            dHF = vlen(e)
            if abs(c - r) < dHF < c + r:
                e = vmul(e, 1.0 / dHF)
                along = (r * r - c * c + dHF * dHF) / (2.0 * dHF)
                rad = math.sqrt(max(r * r - along * along, 0.0))
                C = vadd(H, vmul(e, along))
                q = vsub(K, C)
                q = vnorm(vsub(q, vmul(e, vdot(q, e))))
                K = vadd(C, vmul(q, rad))
                dir_c = vnorm(vsub(F, K))
        hint = mvec(mmul(Rp[par], mT(self.B[par]["R"])), k["hint"])
        # 2-bone IK (soft limit near full extension)
        d = vsub(K, H)
        D = vlen(d)
        uu = vmul(d, 1.0 / D)
        Dmax = (a + b) * 0.9995
        Dsoft = (a + b) * 0.985
        Dc = D
        if D > Dsoft:
            Dc = Dsoft + (Dmax - Dsoft) * (1.0 - math.exp(-(D - Dsoft) / (Dmax - Dsoft)))
        Dmin = abs(a - b) + 0.02
        if Dc < Dmin:
            Dc = Dmin
        x = (a * a - b * b + Dc * Dc) / (2.0 * Dc)
        hgt = math.sqrt(max(a * a - x * x, 0.0))
        w = vnorm(vsub(hint, vmul(uu, vdot(hint, uu))))
        J = vadd(H, vadd(vmul(uu, x), vmul(w, hgt)))
        Kc = vadd(H, vmul(uu, Dc))
        # bones
        Rp[c1] = mmul(rot_between(col(R0_1, 1), vsub(J, H)), R0_1); Pp[c1] = H
        R0, h2 = self.follow(c2, Rp, Pp)
        Rp[c2] = mmul(rot_between(col(R0, 1), vsub(Kc, h2)), R0); Pp[c2] = h2
        R0, h3 = self.follow(c3, Rp, Pp)
        Rp[c3] = mmul(rot_between(col(R0, 1), dir_c), R0); Pp[c3] = h3
        R0, h4 = self.follow(c4, Rp, Pp)
        Rp[c4] = mmul(Rr, self.B[c4]["R"]); Pp[c4] = h4
        R0, h5 = self.follow(c5, Rp, Pp)
        Rp[c5] = R0; Pp[c5] = h5
        err = vlen(vsub(h4, F))
        self.diag.append((self.t, key, stance, D / (a + b), err, P, h4))

    # ---- full pose
    def pose(self, t):
        self.t = t
        B = self.B
        Rp, Pp = {}, {}
        z, pitch, flex = self.body_curves(t)
        # arm swing: left arm forward at arm_peak
        arm_peak = 0.30
        sw = math.cos(TAU * (t - arm_peak))
        for name in self.order:
            b = B[name]
            if name in self.leg_of:
                key, i = self.leg_of[name]
                if i == 0:
                    self.solve_leg(key, Rp, Pp)
                continue
            if b["parent"] is None:          # pelvis (root)
                Rp[name] = mmul(rot_x(pitch + flex), b["R"])
                Pp[name] = (b["h"][0], b["h"][1], z)
                continue
            R0, head = self.follow(name, Rp, Pp)
            Pp[name] = head
            if name in ("spine1", "spine2", "spine3"):
                extra = {"spine1": 0.6, "spine2": 0.0, "spine3": -0.6}[name] * flex
                Rp[name] = mmul(rot_x(pitch + extra), b["R"])
            elif name.startswith("torso"):
                # absolute orientation: the human torso only partly follows the horse body's pitch,
                # leans into the run and counter-twists against the arm swing (accumulated up the chain)
                k = {"torso1": 1.0, "torso2": 2.0, "torso3": 3.0}[name] / 3.0
                lean = 5.0 * D2R + 0.35 * pitch + wave(t, 2.0 * D2R, 0.55)
                twist = -4.0 * D2R * sw
                Rp[name] = mmul(rot_z(twist * k), mmul(rot_x(lean * k), b["R"]))
            elif name in ("neck1", "neck2", "head"):
                Rp[name] = mmul(rot_x({"neck1": 4.0, "neck2": 2.0, "head": 0.0}[name] * D2R
                                      + wave(t, 1.5 * D2R, 0.1)), b["R"])
            elif name.startswith("arm_upper"):
                s = sw if name.endswith(".L") else -sw
                ang = -(12.0 + 32.0 * s) * D2R          # negative about +X = forward
                Rp[name] = mmul(rot_axis(self.lateral(b["parent"], Rp), ang), R0)
            elif name.startswith("arm_lower"):
                s = sw if name.endswith(".L") else -sw
                ang = -(70.0 + 18.0 * s) * D2R
                Rp[name] = mmul(rot_axis(self.lateral(b["parent"], Rp), ang), R0)
            elif name.startswith("hand."):
                Rp[name] = mmul(rot_axis(self.lateral(b["parent"], Rp), -10.0 * D2R), R0)
            elif name.startswith("tail"):
                idx = {"tail1": 0, "tail2": 1, "tail3": 2, "tail4": 3, "tail_end": 4}[name]
                base = [22.0, 8.0, 6.0, 4.0, 2.0][idx]
                amp = [3.0, 5.0, 7.0, 9.0, 10.0][idx]
                ang = (base + amp * math.cos(TAU * (t - 0.95 - 0.08 * idx))) * D2R
                Rp[name] = mmul(rot_axis(self.lateral(b["parent"], Rp), ang), R0)
            else:
                Rp[name] = R0
        return Rp, Pp

    def basis(self, Rp, Pp):
        out = {}
        for name in self.order:
            b = self.B[name]
            if b["parent"] is None:
                RB = mmul(mT(b["R"]), Rp[name])
                loc = mvec(mT(b["R"]), vsub(Pp[name], b["h"]))
            else:
                pb = self.B[b["parent"]]
                RB = mmul(mmul(mmul(mT(b["R"]), pb["R"]), mT(Rp[b["parent"]])), Rp[name])
                loc = (0.0, 0.0, 0.0)
            out[name] = (quat_from_mat(RB), loc)
        return out

def phase_of_frame(f):
    return wrap((f - 1) / N)

# ------------------------------------------------------------------------------------------------ Blender
def build_action():
    rig = bpy.data.objects["rig"]
    bones, order = load_rig_bpy()
    sol = Solver(bones, order)
    frames = list(range(1, N + 2))
    keys = {}
    for f in frames:
        Rp, Pp = sol.pose(phase_of_frame(f))
        keys[f] = sol.basis(Rp, Pp)

    scene = bpy.context.scene
    scene.render.fps = FPS
    scene.render.fps_base = 1.0
    scene.frame_start = 1
    scene.frame_end = N

    for a in [a for a in bpy.data.actions if a.name == ACTION_NAME]:
        bpy.data.actions.remove(a)
    act = bpy.data.actions.new(ACTION_NAME)
    if rig.animation_data is None:
        rig.animation_data_create()
    rig.animation_data.action = act

    for name in sol.order:
        pb = rig.pose.bones[name]
        pb.rotation_mode = "QUATERNION"
        pb.scale = (1.0, 1.0, 1.0)
        series = {("rotation_quaternion", i): [keys[f][name][0][i] for f in frames] for i in range(4)}
        series.update({("location", i): [keys[f][name][1][i] for f in frames] for i in range(3)})
        for (prop, i), vals in series.items():
            fc = act.fcurves.new(data_path='pose.bones["%s"].%s' % (name, prop), index=i, action_group=name)
            fc.keyframe_points.add(len(frames))
            for kp, f, v in zip(fc.keyframe_points, frames, vals):
                kp.co = (float(f), float(v))
                kp.interpolation = "LINEAR"
            fc.update()

    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    act["speed_mps"] = float(SPEED)
    scene.frame_set(1)
    print("[anim_script] action '%s': %d frames, loop 1..%d, speed %.2f m/s" % (act.name, N, N + 1, SPEED))

# ------------------------------------------------------------------------------------------------ offline
def offline(dump_path, out_path):
    bones, order = load_rig_dump(dump_path)
    sol = Solver(bones, order)
    frames = []
    for f in range(1, N + 2):
        Rp, Pp = sol.pose(phase_of_frame(f))
        frames.append({n: [Rp[n], Pp[n]] for n in Rp})
        sol.basis(Rp, Pp)
    json.dump(dict(N=N, fps=FPS, speed=SPEED, frames=frames), open(out_path, "w"))
    worst = {}
    for t, key, stance, ratio, err, P, h4 in sol.diag:
        w = worst.setdefault(key, [0.0, 0.0, 0.0])
        if stance:
            w[0] = max(w[0], ratio); w[1] = max(w[1], err)
        else:
            w[2] = max(w[2], ratio)
    for key, w in worst.items():
        print("%s  stance max reach %.3f  stance fetlock err %.4f  swing max reach %.3f" % (key, w[0], w[1], w[2]))
    if "-v" in sys.argv:
        for t, key, stance, ratio, err, P, h4 in sol.diag:
            print("  t=%.3f %s %s reach=%.3f err=%.3f tip=(%.2f,%.2f) fet=(%.2f,%.2f)"
                  % (t, key, "ST" if stance else "sw", ratio, err, P[1], P[2], h4[1], h4[2]))

if __name__ == "__main__":
    if bpy is None:
        offline(sys.argv[sys.argv.index("--offline") + 1], sys.argv[sys.argv.index("--offline") + 2])
    else:
        build_action()
