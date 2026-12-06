# Centaur (criatura-3) -- in-place looping WALK cycle.
#   blender -b rig.blend -P anim_script.py
# Creates ONE action "walk" on armature "rig" (frames 1..1+N, frame 1+N == frame 1) with action["speed_mps"].
#
# Everything is solved analytically here (no constraints, nothing to bake): the hooves are planted in world space
# during stance (they move backwards in armature space at exactly speed_mps), each leg is solved with a planar
# 3-segment IK (fore: elbow solved, carpus prescribed; hind: stifle solved, hock coupled to it like the equine
# reciprocal apparatus), the barrel height/pitch is derived from what the planted legs can reach, and the
# human torso, arms, head and tail are layered on top with FK.  Every bone gets a key on every frame.
import math

try:
    import bpy
except ImportError:          # allows the motion maths to be checked outside Blender
    bpy = None

# ----------------------------------------------------------------------------------------------------------------
# gait parameters
ACTION_NAME = "walk"
FPS = 24
N = 32                         # frames per cycle (1.33 s)
BETA = 0.75                    # duty factor (>= 0.75 -> always 3 hooves down)
E = 0.32                       # half of the stance excursion of a hoof in armature space (m)
L = 2.0 * E / BETA             # stride length (m)
SPEED = L / (N / FPS)          # m/s
# lateral-sequence walk: LH, LF, RH, RF footfalls a quarter cycle apart
PHASE = {"HL": 0.0, "FL": 0.25, "HR": 0.5, "FR": 0.75}

LEGS = {
    "FL": ("F", ["fore_upper.L", "fore_lower.L", "fore_cannon.L", "fore_hoof.L", "fore_toe.L"]),
    "FR": ("F", ["fore_upper.R", "fore_lower.R", "fore_cannon.R", "fore_hoof.R", "fore_toe.R"]),
    "HL": ("H", ["hind_thigh.L", "hind_shin.L", "hind_cannon.L", "hind_hoof.L", "hind_toe.L"]),
    "HR": ("H", ["hind_thigh.R", "hind_shin.R", "hind_cannon.R", "hind_hoof.R", "hind_toe.R"]),
}
KIND = {
    #   center: stance centre of the fetlock relative to the girdle joint (y, + = back)
    #   clear:  peak height of the lowest hoof point in swing;  flex: peak hoof (fetlock+pastern) flexion
    #   margin: minimum flexion kept at the solved joint when the leg is at full stretch
    #   fore only: slide = fore-aft scapula slide, sling = max vertical shoulder-joint travel on the thorax,
    #              elbow = elbow flexion the sling tries to hold during stance
    #   j1_swing: extra elbow/stifle flexion at mid-swing (the carpus/hock fold is solved from the hoof path)
    "F": dict(center=-0.03, clear=0.10, flex=math.radians(55), margin=math.radians(4), j1_swing=math.radians(22),
              slide=0.035, sling=0.035, elbow=math.radians(12)),
    "H": dict(center=0.02, clear=0.09, flex=math.radians(45), margin=math.radians(4), j1_swing=math.radians(14),
              kappa=1.4),
}
SWAY = 0.028                   # lateral shift of the barrel towards the supporting side (m)
ROLL = math.radians(0.8)
YAW = math.radians(1.0)
BOB_MAX = 0.03                 # cap on peak-to-peak vertical oscillation of the hips (m)
BOB_MAX_FORE = 0.022           # same for the withers
H_MARGIN = 0.003
LATE0 = 0.375                  # fore swing: from here on the carpus extension drives the hoof height
PIVOT = (0.0, -0.125, 1.10)    # barrel pitch/roll pivot
SHOULDER_MID = (0.0, -0.6, 1.12)
HIP_MID = (0.0, 0.35, 1.08)

ARM_SWING = math.radians(13)
TORSO_YAW = math.radians(3.0)
TAIL_SWAY = math.radians(5.0)


# ----------------------------------------------------------------------------------------------------------------
# tiny linear algebra (pure python so it runs anywhere)
def vadd(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def vsub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def vmul(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def vdot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def vcross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def vlen(a): return math.sqrt(vdot(a, a))


def vnorm(a):
    n = vlen(a)
    return (a[0] / n, a[1] / n, a[2] / n)


def mmul(A, B):
    return tuple(tuple(A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j] for j in range(3)) for i in range(3))


def mvec(A, v): return tuple(A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2] for i in range(3))
def mT(A): return tuple(tuple(A[j][i] for j in range(3)) for i in range(3))
def col(A, j): return (A[0][j], A[1][j], A[2][j])


I3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def maxis(axis, ang):
    x, y, z = vnorm(axis)
    c, s = math.cos(ang), math.sin(ang)
    C = 1.0 - c
    return ((c + x * x * C, x * y * C - z * s, x * z * C + y * s),
            (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
            (z * x * C - y * s, z * y * C + x * s, c + z * z * C))


def rx(a): return maxis((1.0, 0.0, 0.0), a)
def ry(a): return maxis((0.0, 1.0, 0.0), a)
def rz(a): return maxis((0.0, 0.0, 1.0), a)


def mbetween(a, b):
    a, b = vnorm(a), vnorm(b)
    ax = vcross(a, b)
    s = vlen(ax)
    if s < 1e-12:
        return I3
    return maxis(ax, math.atan2(s, vdot(a, b)))


def mpow(R, t):
    """Rotation R scaled to the fraction t of its angle."""
    tr = max(-1.0, min(3.0, R[0][0] + R[1][1] + R[2][2]))
    ang = math.acos(max(-1.0, min(1.0, (tr - 1.0) * 0.5)))
    if ang < 1e-9:
        return I3
    ax = (R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1])
    if vlen(ax) < 1e-12:
        return I3
    return maxis(ax, ang * t)


def quat(A):
    tr = A[0][0] + A[1][1] + A[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = (0.25 * s, (A[2][1] - A[1][2]) / s, (A[0][2] - A[2][0]) / s, (A[1][0] - A[0][1]) / s)
    elif A[0][0] > A[1][1] and A[0][0] > A[2][2]:
        s = math.sqrt(1.0 + A[0][0] - A[1][1] - A[2][2]) * 2.0
        q = ((A[2][1] - A[1][2]) / s, 0.25 * s, (A[0][1] + A[1][0]) / s, (A[0][2] + A[2][0]) / s)
    elif A[1][1] > A[2][2]:
        s = math.sqrt(1.0 + A[1][1] - A[0][0] - A[2][2]) * 2.0
        q = ((A[0][2] - A[2][0]) / s, (A[0][1] + A[1][0]) / s, 0.25 * s, (A[1][2] + A[2][1]) / s)
    else:
        s = math.sqrt(1.0 + A[2][2] - A[0][0] - A[1][1]) * 2.0
        q = ((A[1][0] - A[0][1]) / s, (A[0][2] + A[2][0]) / s, (A[1][2] + A[2][1]) / s, 0.25 * s)
    n = math.sqrt(sum(c * c for c in q))
    q = tuple(c / n for c in q)
    return q if q[0] >= 0.0 else tuple(-c for c in q)


# rigid transforms X = (R, t):  p -> R p + t   (armature space; t of a bone matrix is its head)
def xmul(X, Y): return (mmul(X[0], Y[0]), vadd(mvec(X[0], Y[1]), X[1]))


def xinv(X):
    Rt = mT(X[0])
    return (Rt, vmul(mvec(Rt, X[1]), -1.0))


def xapp(X, p): return vadd(mvec(X[0], p), X[1])


# ----------------------------------------------------------------------------------------------------------------
# timing curves
def clamp01(x): return 0.0 if x < 0.0 else (1.0 if x > 1.0 else x)


def minjerk(x):
    x = clamp01(x)
    return x * x * x * (10.0 + x * (-15.0 + 6.0 * x))


def rf(s, a, b, c):
    """Eased rise/fall: 0 until a, up to 1 at b, back to 0 at c (zero velocity and acceleration at a, b, c)."""
    if s <= a or s >= c:
        return 0.0
    if s < b:
        return minjerk((s - a) / (b - a))
    return 1.0 - minjerk((s - b) / (c - b))


def smooth(s):
    s = clamp01(s)
    return s * s * (3.0 - 2.0 * s)


def wave(p, at):  # cosine, 1 at phase `at`
    return math.cos(2.0 * math.pi * (p - at))


# ----------------------------------------------------------------------------------------------------------------
class Rig:
    """Rest data: bones {name: dict(parent, R, head, length)} and low mesh verts [(co, {group: w})]."""

    def __init__(self, bones, low_verts):
        self.b = bones
        self.order = []
        placed = set()
        while len(self.order) < len(bones):
            for n, d in bones.items():
                if n not in placed and (d["parent"] is None or d["parent"] in placed):
                    self.order.append(n)
                    placed.add(n)
        self.rest = {n: (d["R"], d["head"]) for n, d in bones.items()}
        self.rel = {}
        for n, d in bones.items():
            if d["parent"]:
                self.rel[n] = xmul(xinv(self.rest[d["parent"]]), self.rest[n])
        self.legs = {}
        for leg, (kind, ch) in LEGS.items():
            self.legs[leg] = self._leg(leg, kind, ch, low_verts)

    def _leg(self, leg, kind, ch, low):
        b = self.b
        g = {}
        g["kind"], g["chain"] = kind, ch
        g["lens"] = [b[n]["length"] for n in ch[:3]]
        heads = [b[n]["head"] for n in ch[:4]]

        def ang(v):  # sagittal angle from straight down, + = towards the back (+Y)
            return math.atan2(v[1], -v[2])
        a = [ang(vsub(heads[i + 1], heads[i])) for i in range(3)]
        g["j1_rest"], g["j2_rest"] = a[1] - a[0], a[2] - a[1]
        g["A_rest"] = heads[0]
        g["F_rest"] = heads[3]
        g["T_rest"] = b[ch[4]]["head"]
        feet = [(co, w) for co, w in low if (w.get(ch[3], 0.0) + w.get(ch[4], 0.0)) > 0.5 and co[2] < 0.15]
        sole = [co for co, w in feet if co[2] < 0.01]
        g["P_rest"] = (sum(c[0] for c in sole) / len(sole), min(co[1] for co, w in feet), 0.0)
        g["foot_verts"] = feet
        k = KIND[kind]
        g["dyc"] = (heads[0][1] + k["center"]) - heads[3][1]
        g["d_lim"] = self.reach(g, self.phi_lo(g) + k["margin"], 0.0)
        if kind == "F":
            g["d_t"] = self.reach(g, self.phi_lo(g) + k["elbow"], 0.0)
        return g

    # --- planar 3-segment chain: phi = upper joint flexion, psi = extra lower joint flexion ---------------------
    #   fore: elbow (lower swings forward) / carpus (cannon folds back)
    #   hind: stifle (shin swings back) / hock (cannon swings forward), hock coupled to the stifle by kappa
    # stance: psi = 0 and phi is solved;  swing: phi is prescribed and psi is solved (the carpus/hock fold lifts
    # the hoof, as in a real equine swing)
    @staticmethod
    def joints(g, phi, psi):
        if g["kind"] == "F":
            return g["j1_rest"] - phi, g["j2_rest"] + psi
        return g["j1_rest"] + phi, g["j2_rest"] - KIND["H"]["kappa"] * phi - psi

    @staticmethod
    def phi_lo(g):  # straight solved joint
        return g["j1_rest"] if g["kind"] == "F" else -g["j1_rest"]

    @classmethod
    def end(cls, g, phi, psi):
        j1, j2 = cls.joints(g, phi, psi)
        a = (0.0, j1, j1 + j2)
        l = g["lens"]
        return (sum(l[i] * math.cos(a[i]) for i in range(3)), sum(l[i] * math.sin(a[i]) for i in range(3)), a)

    @classmethod
    def reach(cls, g, phi, psi):
        ex, ey, _ = cls.end(g, phi, psi)
        return math.hypot(ex, ey)

    @classmethod
    def solve_phi(cls, g, d, psi):
        lo, hi = cls.phi_lo(g), math.radians(150)
        if cls.reach(g, lo, psi) <= d:
            return lo, False
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if cls.reach(g, mid, psi) > d:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi), True

    @classmethod
    def psi_max_reach(cls, g, phi):
        """psi giving the longest chain for this phi (third segment aligned with the first two)."""
        j1 = cls.joints(g, phi, 0.0)[0]
        l1, l2 = g["lens"][0], g["lens"][1]
        j2 = math.atan2(l2 * math.sin(j1), l1 + l2 * math.cos(j1)) - j1
        return j2 - g["j2_rest"] if g["kind"] == "F" else g["j2_rest"] - KIND["H"]["kappa"] * phi - j2

    @classmethod
    def solve_psi(cls, g, d, phi):
        # search from the longest configuration so the reach is monotonic in psi
        lo, hi = max(0.0, cls.psi_max_reach(g, phi)), math.radians(140)
        if cls.reach(g, phi, lo) < d:
            return None
        if cls.reach(g, phi, hi) > d:
            return hi
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if cls.reach(g, phi, mid) > d:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)


# ----------------------------------------------------------------------------------------------------------------
def foot_state(rig, leg, p, z_override=None):
    """Hoof pivot point P (front of the sole), hoof flexion about P, swing parameter s (None in stance)."""
    g = rig.legs[leg]
    k = KIND[g["kind"]]
    u = (p - PHASE[leg]) % 1.0
    if u < BETA:
        dy, z, th, s = g["dyc"] - E + 2.0 * E * u / BETA, 0.0, 0.0, None
    else:
        s = (u - BETA) / (1.0 - BETA)
        # world-space forward travel of the hoof (eased, done between 10% and 90% of the swing) minus body travel
        # (fore: travel done by 75% of the swing; the strut then settles straight down onto its spot)
        travel = (s - 0.1) / (0.65 if g["kind"] == "F" else 0.8)
        dy = g["dyc"] + E - (L * minjerk(travel) - (1.0 - BETA) * L * s)
        # eased lift; the travel is over before the hoof gets low, so it never skims the ground while moving
        z = k["clear"] * rf(s, 0.0, 0.45, 1.05)
        th = k["flex"] * (rf(s, 0.05, 0.4, 0.9) if g["kind"] == "F" else rf(s, 0.05, 0.45, 0.85))
    if z_override is not None:
        z = z_override
    P0 = g["P_rest"]
    P = (P0[0], P0[1] + dy, P0[2] + z)
    Rf = rx(th)
    F = vadd(P, mvec(Rf, vsub(g["F_rest"], P0)))
    Th = vadd(P, mvec(Rf, vsub(g["T_rest"], P0)))
    return dict(P=P, Rf=Rf, F=F, Th=Th, s=s, rel=(dy - g["dyc"]) / E)


def body_xform(dz, alpha, sx, roll, yaw):
    R = mmul(rz(yaw), mmul(rx(alpha), ry(roll)))
    t = vadd(vsub(PIVOT, mvec(R, PIVOT)), (sx, 0.0, dz))
    return (R, t)


def body_motion(p):
    sx = -SWAY * wave(p, 0.0)          # towards the right (-X) while the left legs swing (around p = 0)
    roll = -ROLL * wave(p, 0.0)
    yaw = YAW * math.sin(2.0 * math.pi * p)
    return sx, roll, yaw


class Walk:
    def __init__(self, rig):
        self.rig = rig
        self.heights = None
        self.stats = dict(unreached=0, max_miss=0.0, psi_clamped=0)
        self._fit_heights()

    # --- girdle joints ----------------------------------------------------------------------------------------
    # Hind: hip joints are fixed in the pelvis, so the pelvis height follows what the planted hind legs can reach.
    # Fore: like a horse's thoracic sling, each shoulder joint may ride up/down on the thorax (and slide fore-aft
    # with the scapula), so a planted fore leg stays an almost straight strut while the trunk bobs only a little.
    def _anchor(self, M, Rb, leg, rel):
        rig = self.rig
        ch = rig.legs[leg]["chain"]
        A = xmul(M[rig.b[ch[0]]["parent"]], rig.rel[ch[0]])[1]
        if leg[0] == "F":
            A = vadd(A, mvec(Rb, (0.0, KIND["F"]["slide"] * rel, 0.0)))
        return A

    def _fore_ideal(self, leg, T, u):
        """Height the shoulder joint of a planted fore leg wants (elbow at its target flexion) and its anchor."""
        g = self.rig.legs[leg]
        rel = 2.0 * u / BETA - 1.0
        S = self._anchor(self._trunk(T), T[0], leg, rel)
        F = (g["F_rest"][0], g["F_rest"][1] + g["dyc"] + E * rel, g["F_rest"][2])
        dx, dy = S[0] - F[0], S[1] - F[1]
        return F[2] + math.sqrt(max(0.0, g["d_t"] ** 2 - dx * dx - dy * dy)), S

    def _sling_stance(self, leg, p, u):
        H, S = self._fore_ideal(leg, self.body(p)[0], u)
        V = KIND["F"]["sling"]
        return max(-V, min(V, H - S[2]))

    def _sling(self, leg, p):
        u = (p - PHASE[leg]) % 1.0
        if u <= BETA:
            return self._sling_stance(leg, p, u)
        s = (u - BETA) / (1.0 - BETA)
        v0 = self._sling_stance(leg, p - (u - BETA), BETA)        # value at lift-off
        v1 = self._sling_stance(leg, p + (1.0 - u), 0.0)          # value at the next touch-down
        return v0 + (v1 - v0) * s * s * (3.0 - 2.0 * s)

    def _girdle_joint(self, leg, M, Rb, fs, p):
        A = self._anchor(M, Rb, leg, fs["rel"])
        if leg[0] == "F":
            A = vadd(A, (0.0, 0.0, self._sling(leg, p)))
        return A

    def _fit_heights(self):
        rig = self.rig
        lim = {"F": [], "H": []}
        ideals = []
        for k in range(N):
            p = k / N
            sx, roll, yaw = body_motion(p)
            T = body_xform(0.0, 0.0, sx, roll, yaw)
            M = self._trunk(T)
            mids = {"F": xapp(T, SHOULDER_MID), "H": xapp(T, HIP_MID)}
            hind, fore = 9.0, []
            ideals.append(fore)
            for leg in LEGS:
                g = rig.legs[leg]
                u = (p - PHASE[leg]) % 1.0
                if u > BETA:
                    continue
                if g["kind"] == "F":
                    H, S = self._fore_ideal(leg, T, u)
                    fore.append(H - (S[2] - mids["F"][2]))
                    continue
                fs = foot_state(rig, leg, p)
                A = self._anchor(M, T[0], leg, fs["rel"])
                F = fs["F"]
                dx, dy = A[0] - F[0], A[1] - F[1]
                zA = F[2] + math.sqrt(max(0.0, g["d_lim"] ** 2 - dx * dx - dy * dy))
                hind = min(hind, zA - (A[2] - mids["H"][2]) - H_MARGIN)
            lim["F"].append(sum(fore) / len(fore))
            lim["H"].append(hind)
        self.lim = lim
        self.coef = {"F": self._lowpass(lim["F"], cap=BOB_MAX_FORE, feasible=False),
                     "H": self._lowpass(lim["H"])}
        # centre the shoulder-sling travel the planted fore legs ask for
        vs = [h - self._series(self.coef["F"], k / N) for k in range(N) for h in ideals[k]]
        self.coef["F"][0] += 0.5 * (max(vs) + min(vs))

    @staticmethod
    def _series(c, p):
        return c[0] + sum(a * math.cos(2 * math.pi * h * p) + b * math.sin(2 * math.pi * h * p)
                          for h, (a, b) in enumerate(c[1:], start=1))

    def _lowpass(self, y, H=2, cap=None, feasible=True):
        cap = BOB_MAX if cap is None else cap
        n = len(y)
        c = [sum(y) / n]
        for h in range(1, H + 1):
            a = 2.0 / n * sum(y[k] * math.cos(2 * math.pi * h * k / n) for k in range(n))
            b = 2.0 / n * sum(y[k] * math.sin(2 * math.pi * h * k / n) for k in range(n))
            c.append((a, b))
        vals = [self._series(c, k / n) for k in range(n)]
        mean = c[0]
        pp = max(vals) - min(vals)
        if pp > cap:                         # flatten the bob
            f = cap / pp
            c = [mean] + [(a * f, b * f) for a, b in c[1:]]
            vals = [self._series(c, k / n) for k in range(n)]
        if feasible:                         # stay under the reach limit on every frame
            c[0] -= max(v - lim for v, lim in zip(vals, y))
        return c

    def girdle_heights(self, p):
        return self._series(self.coef["F"], p), self._series(self.coef["H"], p)

    def body(self, p):
        sx, roll, yaw = body_motion(p)
        zs_t, zh_t = self.girdle_heights(p)
        dz, al = 0.0, 0.0
        for _ in range(8):
            T = body_xform(dz, al, sx, roll, yaw)
            es = zs_t - xapp(T, SHOULDER_MID)[2]
            eh = zh_t - xapp(T, HIP_MID)[2]
            al += (es - eh) / (SHOULDER_MID[1] - HIP_MID[1])     # d(zs - zh)/d(alpha) ~ ys - yh
            dz += 0.5 * (es + eh)
        return body_xform(dz, al, sx, roll, yaw), al, roll

    # --- FK helpers ----------------------------------------------------------------------------------------
    def _fk(self, M, n, D=None, dloc=None):
        X = xmul(M[self.rig.b[n]["parent"]], self.rig.rel[n])
        if D is not None:
            X = (mmul(D, X[0]), X[1])
        if dloc is not None:
            X = (X[0], vadd(X[1], dloc))
        return X

    def _trunk(self, T):
        M = {"pelvis": xmul(T, self.rig.rest["pelvis"])}
        for n in ("spine1", "spine2", "spine3"):
            M[n] = self._fk(M, n)
        return M

    # --- one leg -------------------------------------------------------------------------------------------
    def _reach_target(self, leg, p):
        """Girdle joint, foot state and girdle->fetlock distance of a leg at phase p (trunk evaluated at p)."""
        T = self.body(p)[0]
        M = self._trunk(T)
        fs = foot_state(self.rig, leg, p)
        A = self._girdle_joint(leg, M, T[0], fs, p)
        return A, fs, vlen(vsub(fs["F"], A))

    def _stance_phi(self, leg, p):
        g = self.rig.legs[leg]
        return self.rig.solve_phi(g, self._reach_target(leg, p)[2], 0.0)[0]

    def _phi_swing(self, leg, p, s):
        """Prescribed elbow/stifle flexion during swing: lift-off value -> touch-down value plus a mid-swing fold."""
        g = self.rig.legs[leg]
        uu = (p - PHASE[leg]) % 1.0
        ph0 = self._stance_phi(leg, p - (uu - BETA))              # at lift-off
        ph1 = self._stance_phi(leg, p + (1.0 - uu))               # at the next touch-down
        return ph0 + (ph1 - ph0) * smooth(s) + KIND[g["kind"]]["j1_swing"] * rf(s, 0.0, 0.4, 1.0)

    def _late_fore_foot(self, leg, p, fs, A):
        """Second half of a fore swing: the carpus extends on a smooth schedule and the hoof height follows from
        the leg (instead of the other way round), so the strut straightens progressively before touch-down."""
        rig = self.rig
        g = rig.legs[leg]
        s = fs["s"]
        p0 = p - (s - LATE0) * (1.0 - BETA)                        # phase where the blend starts
        A0, fs0, d0 = self._reach_target(leg, p0)
        psi0 = rig.solve_psi(g, d0, self._phi_swing(leg, p0, LATE0)) or 0.0
        k = (1.0 - clamp01((s - LATE0) / (1.0 - LATE0))) ** 2     # extend early, settle gently
        w = smooth((s - LATE0) / 0.2)
        phi = self._phi_swing(leg, p, s)
        psi_p = rig.solve_psi(g, vlen(vsub(fs["F"], A)), phi)      # what the plain hoof path would need
        psi_t = psi0 * k if psi_p is None else (1.0 - w) * psi_p + w * psi0 * k
        dt = rig.reach(g, phi, psi_t)
        lo, hi = 0.0, 0.4                                          # hoof height giving that girdle distance
        if vlen(vsub(foot_state(rig, leg, p, lo)["F"], A)) < dt:
            return fs, None
        for _ in range(50):
            mid = 0.5 * (lo + hi)
            if vlen(vsub(foot_state(rig, leg, p, mid)["F"], A)) > dt:
                lo = mid
            else:
                hi = mid
        return foot_state(rig, leg, p, 0.5 * (lo + hi)), (phi, psi_t)

    def _leg(self, M, Rb, leg, p, info):
        rig = self.rig
        g = rig.legs[leg]
        ch = g["chain"]
        fs = foot_state(rig, leg, p)
        A = self._girdle_joint(leg, M, Rb, fs, p)
        late = None
        if g["kind"] == "F" and fs["s"] and fs["s"] > LATE0:
            fs, late = self._late_fore_foot(leg, p, fs, A)
        F = fs["F"]
        AF = vsub(F, A)
        d = vlen(AF)
        u = vnorm(AF)
        n = col(Rb, 0)
        n = vnorm(vsub(n, vmul(u, vdot(n, u))))
        e2 = vcross(n, u)
        psi = 0.0
        if not fs["s"]:                                           # stance (and the lift-off frame)
            phi, ok = rig.solve_phi(g, d, 0.0)
        elif late is not None:
            (phi, psi), ok = late, True
        else:
            phi = self._phi_swing(leg, p, fs["s"])
            psi = rig.solve_psi(g, d, phi)
            ok = True
            if psi is None:                                       # too far even with a straight carpus/hock
                psi = 0.0
                phi, ok = rig.solve_phi(g, d, 0.0)
                self.stats["psi_clamped"] += 1
        ex, ey, a = rig.end(g, phi, psi)
        gam = math.atan2(ey, ex)
        pts = [A]
        dirs = []
        for i in range(3):
            ai = a[i] - gam
            dv = vadd(vmul(u, math.cos(ai)), vmul(e2, math.sin(ai)))
            dirs.append(dv)
            pts.append(vadd(pts[-1], vmul(dv, g["lens"][i])))
        miss = vlen(vsub(pts[3], F))
        if not ok or miss > 1e-4:
            self.stats["unreached"] += 1
        self.stats["max_miss"] = max(self.stats["max_miss"], miss)
        for i in range(3):
            Rr = rig.rest[ch[i]][0]
            Rref = mmul(Rb, Rr)
            M[ch[i]] = (mmul(mbetween(col(Rref, 1), dirs[i]), Rref), pts[i])
        M[ch[3]] = (mmul(fs["Rf"], rig.rest[ch[3]][0]), F)
        M[ch[4]] = (mmul(fs["Rf"], rig.rest[ch[4]][0]), fs["Th"])
        if info is not None:
            info[leg] = dict(phi=phi, psi=psi, d=d, miss=miss, j=rig.joints(g, phi, psi), fs=fs)

    # --- full pose (armature-space bone matrices) -----------------------------------------------------------
    def pose(self, p, info=None):
        rig = self.rig
        T, alpha, roll = self.body(p)
        Rb = T[0]
        M = self._trunk(T)
        for leg in LEGS:
            self._leg(M, Rb, leg, p, info)
        tw = 2.0 * math.pi
        # human torso: stays upright against the barrel pitch/roll, twists with the arm swing
        yaw_t = -TORSO_YAW * wave(p, 0.79)
        M["torso1"] = self._fk(M, "torso1", mmul(rz(0.3 * yaw_t), mmul(rx(-0.85 * alpha), ry(-0.7 * roll))))
        M["torso2"] = self._fk(M, "torso2", rz(0.35 * yaw_t))
        M["torso3"] = self._fk(M, "torso3", rz(0.35 * yaw_t))
        Rn = mmul(M["torso3"][0], mT(rig.rest["torso3"][0]))
        M["neck1"] = self._fk(M, "neck1", mpow(mT(Rn), 0.4))
        M["neck2"] = self._fk(M, "neck2")
        Rn2 = mmul(M["neck2"][0], mT(rig.rest["neck2"][0]))
        M["head"] = self._fk(M, "head", mpow(mT(Rn2), 0.6))
        M["head_end"] = self._fk(M, "head_end")
        # arms swing against the fore legs (left arm forward while the right fore leg is forward)
        for side, at in ((".L", 0.79), (".R", 0.29)):
            sw = ARM_SWING * wave(p, at)                  # + = forward
            fwd = 0.5 * (1.0 + wave(p, at + 0.03))
            M["clavicle" + side] = self._fk(M, "clavicle" + side, rx(-0.12 * sw))
            M["arm_upper" + side] = self._fk(M, "arm_upper" + side, rx(-sw))
            M["arm_lower" + side] = self._fk(M, "arm_lower" + side, rx(-math.radians(6.0 + 14.0 * fwd)))
            M["hand" + side] = self._fk(M, "hand" + side, rx(-math.radians(4.0) * wave(p, at + 0.12)))
            M["hand_end" + side] = self._fk(M, "hand_end" + side)
        # tail: lagging side-to-side swing
        for i, n in enumerate(("tail1", "tail2", "tail3", "tail4", "tail_end")):
            D = mmul(rz(TAIL_SWAY * (0.6 + 0.15 * i) * math.sin(tw * (p - 0.15 - 0.07 * i))),
                     rx(math.radians(1.5) * wave(p * 2.0, 0.2 + 0.05 * i)))
            M[n] = self._fk(M, n, D)
        for n in rig.order:                                   # anything not handled: follow the parent
            if n not in M:
                M[n] = self._fk(M, n) if rig.b[n]["parent"] else rig.rest[n]
        return M

    def basis(self, M):
        rig = self.rig
        out = {}
        for n in rig.order:
            par = rig.b[n]["parent"]
            if par is None:
                X = xmul(xinv(rig.rest[n]), M[n])
            else:
                X = xmul(xinv(rig.rel[n]), xmul(xinv(M[par]), M[n]))
            out[n] = (X[1], quat(X[0]))
        return out


def frame_phase(f):
    return ((f - 1) % N) / N


# ----------------------------------------------------------------------------------------------------------------
def read_rig_blender():
    rig = bpy.data.objects["rig"]
    bones = {}
    for b in rig.data.bones:
        m = b.matrix_local
        bones[b.name] = dict(parent=b.parent.name if b.parent else None,
                             R=tuple(tuple(m[i][j] for j in range(3)) for i in range(3)),
                             head=tuple(b.head_local), length=b.length)
    body = bpy.data.objects["body"]
    to_arm = rig.matrix_world.inverted() @ body.matrix_world
    names = {g.index: g.name for g in body.vertex_groups}
    low = []
    for v in body.data.vertices:
        co = to_arm @ v.co
        if co.z < 0.25:
            low.append((tuple(co), {names[g.group]: g.weight for g in v.groups if g.weight > 1e-4}))
    return Rig(bones, low)


def main():
    rig_ob = bpy.data.objects["rig"]
    walk = Walk(read_rig_blender())
    frames = list(range(1, N + 2))
    poses = {}
    keys = {}
    for f in frames:
        M = walk.pose(frame_phase(f))
        poses[f] = M
        keys[f] = walk.basis(M)

    old = bpy.data.actions.get(ACTION_NAME)
    if old is not None:
        old.name = ACTION_NAME + "_old"
    act = bpy.data.actions.new(ACTION_NAME)
    act.use_fake_user = True
    for n in walk.rig.order:                 # all pose bones of this rig use QUATERNION rotation
        for path, idx, getter in (("location", 3, lambda k: k[0]), ("rotation_quaternion", 4, lambda k: k[1])):
            for i in range(idx):
                fc = act.fcurves.new('pose.bones["%s"].%s' % (n, path), index=i, action_group=n)
                fc.keyframe_points.add(len(frames))
                co = []
                for f in frames:
                    co += [float(f), float(getter(keys[f][n])[i])]
                fc.keyframe_points.foreach_set("co", co)
                for kp in fc.keyframe_points:
                    kp.interpolation = "LINEAR"
                fc.update()
    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    act["speed_mps"] = float(SPEED)
    if rig_ob.animation_data is None:
        rig_ob.animation_data_create()
    rig_ob.animation_data.action = act
    sc = bpy.context.scene
    sc.render.fps = FPS
    sc.render.fps_base = 1.0
    sc.frame_start, sc.frame_end = 1, N

    # self-check: Blender's evaluated pose matrices against the solved ones
    err = 0.0
    for f in (1, 1 + N // 3, 1 + N // 2, N, N + 1):
        sc.frame_set(f)
        for n in walk.rig.order:
            m = rig_ob.pose.bones[n].matrix
            R, t = poses[f][n]
            err = max(err, max(abs(m[i][3] - t[i]) for i in range(3)),
                      max(abs(m[i][j] - R[i][j]) for i in range(3) for j in range(3)))
    sc.frame_set(1)
    print("WALK: N=%d speed=%.3f m/s stride=%.3f m  pose-check max err=%.2e  stats=%s"
          % (N, SPEED, L, err, walk.stats))


if bpy is not None:
    main()
