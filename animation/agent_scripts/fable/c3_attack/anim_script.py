# Centaur "attack": weight shifts back onto the haunches while the left arm cocks behind the head and the
# right fore hoof lifts (anticipation); the hoof stomps, the body lunges and the left arm whips over and
# down (hit); follow-through, then an eased recovery to the start pose.
#
# Everything is solved analytically here (FK deltas + two-bone IK for arms and legs) and written as plain
# pose-bone keyframes on every frame: no constraints, no helpers, nothing to bake.
#
#   blender -b rig.blend -P anim_script.py
import math

try:
    import bpy
except ImportError:  # lets the kinematics be dry-run outside Blender
    bpy = None

ACTION_NAME = "attack"
N = 66  # loop length in frames; frame 1 + N repeats frame 1

# --------------------------------------------------------------------------- tiny linear algebra
def v_add(a, b): return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
def v_sub(a, b): return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
def v_mul(a, s): return [a[0] * s, a[1] * s, a[2] * s]
def v_dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def v_cross(a, b): return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
def v_len(a): return math.sqrt(v_dot(a, a))
def v_norm(a):
    l = v_len(a)
    return [a[0] / l, a[1] / l, a[2] / l] if l > 1e-12 else [0.0, 0.0, 0.0]
def v_lerp(a, b, u): return [a[i] + (b[i] - a[i]) * u for i in range(3)]

I3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
def m_mul(A, B): return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
def m_vec(A, v): return [A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2] for i in range(3)]
def m_T(A): return [[A[j][i] for j in range(3)] for i in range(3)]
def m_col(A, j): return [A[0][j], A[1][j], A[2][j]]

def rot_axis(axis, ang):
    x, y, z = v_norm(axis)
    c, s = math.cos(ang), math.sin(ang)
    t = 1.0 - c
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]

def rot_x(a): return rot_axis([1, 0, 0], a)
def rot_y(a): return rot_axis([0, 1, 0], a)
def rot_z(a): return rot_axis([0, 0, 1], a)

def rot_between(a, b):
    """Smallest rotation taking unit vector a onto unit vector b."""
    c = v_cross(a, b)
    s = v_len(c)
    d = v_dot(a, b)
    if s < 1e-9:
        if d > 0:
            return I3
        p = v_cross(a, [1, 0, 0])
        if v_len(p) < 1e-6:
            p = v_cross(a, [0, 1, 0])
        return rot_axis(p, math.pi)
    return rot_axis(c, math.atan2(s, d))

def xf_mul(A, B):  # rigid transforms are (R, p)
    return (m_mul(A[0], B[0]), v_add(m_vec(A[0], B[1]), A[1]))

def xf_inv(A):
    Rt = m_T(A[0])
    return (Rt, v_mul(m_vec(Rt, A[1]), -1.0))

def xf_pt(A, p): return v_add(m_vec(A[0], p), A[1])

def quat_from(R):
    tr = R[0][0] + R[1][1] + R[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s]
    elif R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        s = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2
        q = [(R[2][1] - R[1][2]) / s, 0.25 * s, (R[0][1] + R[1][0]) / s, (R[0][2] + R[2][0]) / s]
    elif R[1][1] > R[2][2]:
        s = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2
        q = [(R[0][2] - R[2][0]) / s, (R[0][1] + R[1][0]) / s, 0.25 * s, (R[1][2] + R[2][1]) / s]
    else:
        s = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2
        q = [(R[1][0] - R[0][1]) / s, (R[0][2] + R[2][0]) / s, (R[1][2] + R[2][1]) / s, 0.25 * s]
    l = math.sqrt(sum(c * c for c in q))
    return [c / l for c in q]

def rad(d): return d * math.pi / 180.0
def clamp(x, a, b): return a if x < a else b if x > b else x
def smooth(s):
    s = clamp(s, 0.0, 1.0)
    return s * s * (3 - 2 * s)
def smoother(s):
    s = clamp(s, 0.0, 1.0)
    return s * s * s * (s * (6 * s - 15) + 10)

# --------------------------------------------------------------------------- key poses
# Angles in degrees, armature axes: +X = creature's left, -Y = forward, +Z = up.
# pitch (about X): + leans forward / nose down.  yaw (about Z): + turns left.  roll (about Y): + leans left.
# Arm wrist targets: a?_c = point in rest coordinates carried by the chest (torso3),
#                    aL_s = point in rest coordinates carried by the horse front (spine3), mixed in by aL_w.
S = dict(  # start: relaxed ready stance
    px=0.0, py=0.0, pz=-0.03, ppitch=0.0, pyaw=0.0, proll=0.0,
    sp_pitch=0.0, sp_yaw=0.0,
    to_pitch=2.0, to_yaw=0.0, to_roll=0.0,
    nk_pitch=0.0, nk_yaw=0.0, nk_roll=0.0,
    clL_y=0.0, clL_z=0.0, clR_y=0.0, clR_z=0.0,
    aL_w=0.0, aL_c=(0.40, -0.86, 1.21), aL_s=(0.06, -1.64, 1.36), aL_p=(0.3, 1.0, 0.0),
    aR_w=0.0, aR_c=(-0.40, -0.86, 1.21), aR_s=(-0.25, -1.25, 1.62), aR_p=(-0.3, 1.0, 0.0),
    tl_pitch=0.0, tl_yaw=0.0,
)
W = dict(S)  # wind-up: sit back on the haunches, coil left, left arm cocked behind the head
W.update(
    px=0.03, py=0.08, pz=-0.075, ppitch=-2.0, pyaw=2.5, proll=0.0,
    sp_pitch=-0.7, sp_yaw=1.5,
    to_pitch=-5.0, to_yaw=14.0, to_roll=2.0,
    nk_pitch=5.0, nk_yaw=-9.5, nk_roll=-1.0,
    clL_y=-12.0, clL_z=8.0, clR_y=0.0, clR_z=8.0,
    aL_w=0.0, aL_c=(0.37, -0.44, 2.20), aL_p=(1.0, 0.35, 0.1),
    aR_w=1.0, aR_c=S["aR_c"], aR_s=(-0.25, -1.25, 1.62), aR_p=(-0.5, 0.2, -1.0),
    tl_pitch=-5.0, tl_yaw=5.0,
)
H = dict(S)  # hit: lunge, uncoil to the right, left arm whipped over and down in front
H.update(
    px=-0.01, py=-0.11, pz=-0.04, ppitch=1.5, pyaw=-2.5, proll=0.0,
    sp_pitch=0.7, sp_yaw=-1.5,
    to_pitch=11.0, to_yaw=-13.0, to_roll=-3.0,
    nk_pitch=-8.0, nk_yaw=9.0, nk_roll=1.0,
    clL_y=3.0, clL_z=-12.0, clR_y=0.0, clR_z=-8.0,
    aL_w=1.0, aL_c=W["aL_c"], aL_s=(0.06, -1.64, 1.36), aL_p=(0.8, 0.1, 0.6),
    aR_w=1.0, aR_c=S["aR_c"], aR_s=(-0.62, -0.40, 1.45), aR_p=(-0.3, 0.5, 1.0),
    tl_pitch=11.0, tl_yaw=-6.0,
)
F = dict(H)  # follow-through: the blow carries a little further down and across
F.update(
    py=-0.125, pz=-0.05, ppitch=2.0, pyaw=-3.0,
    to_pitch=13.0, to_yaw=-15.0, to_roll=-3.5,
    nk_pitch=-9.0,
    aL_c=S["aL_c"], aL_s=(-0.08, -1.50, 1.12), aL_p=(0.8, 0.3, 0.4),
    aR_s=(-0.64, -0.36, 1.47),
    tl_pitch=4.0, tl_yaw=-3.0,
)

def e_wind(s):   # quick to rise, long soft settle into the cocked pose
    return math.sin(0.5 * math.pi * s ** 0.7) ** 2
def e_accel(s):  # accelerate all the way into the hit
    return s ** STRIKE_POW
def e_decel(s):  # short carry-through
    return 1.0 - (1.0 - s) ** FOLLOW_POW
STRIKE_POW, FOLLOW_POW = 2.2, 2.5

# Each part of the body has its own timetable (time, pose, ease used to arrive there). The heavy horse body
# starts its lunge first and decelerates last; the torso follows; the striking arm is the last and the fastest.
TIMELINE = {
    "body":  [(1.0, S, None), (22.0, W, e_wind), (37.0, F, smoother), (38.0, F, None), (60.0, S, smoother)],
    "torso": [(1.0, S, None), (23.0, W, e_wind), (35.5, F, smoother), (38.5, F, None), (61.0, S, smoother)],
    "armL":  [(1.0, S, None), (24.0, W, e_wind), (31.0, H, e_accel), (35.5, F, e_decel), (39.0, F, None), (62.0, S, smoother)],
    "armR":  [(1.0, S, None), (23.5, W, e_wind), (34.0, F, smoother), (39.0, F, None), (62.0, S, smoother)],
}
GROUP = {"px": "body", "py": "body", "pz": "body", "pp": "body", "pr": "body", "sp": "body", "tl": "body",
         "to": "torso", "nk": "torso", "aL": "armL", "cl": "armL", "aR": "armR"}

def segment(grp, t):
    """Returns (pose_a, pose_b, u) for a body part at time t."""
    keys = TIMELINE[grp]
    t = clamp(t, 0.0, float(N))
    if t <= keys[0][0]:
        return S, S, 0.0
    for (t0, a, _), (t1, b, ease) in zip(keys, keys[1:]):
        if t <= t1:
            return (a, b, 0.0) if ease is None else (a, b, ease((t - t0) / (t1 - t0)))
    return S, S, 0.0

def par(name, t):
    grp = "armR" if name.startswith("clR") else GROUP[name[:2]]
    a, b, u = segment(grp, t)
    x, y = a[name], b[name]
    if isinstance(x, tuple):
        return [x[i] + (y[i] - x[i]) * u for i in range(3)]
    return x + (y - x) * u

LAG_TAIL = 1.5  # the tail drags behind the body

# right fore hoof: lifted during the wind-up, stomped just before the hit
LIFT_Z, LIFT_Y = 0.26, 0.05
LIFT_GAMMA, LIFT_DELTA = 50.0, 38.0
def lift_fr(t):
    if t <= 4.0 or t >= 28.0:
        return 0.0
    if t <= 14.0:
        return smooth((t - 4.0) / 10.0)
    if t <= 20.0:
        return 1.0 - 0.08 * smooth((t - 14.0) / 6.0)
    s = (t - 20.0) / 8.0  # comes down gathering speed, but touches down without a jolt
    return 0.92 * (1.0 - smooth(s ** 1.3))

BULGE = (0.12, -0.05, 0.28)   # the strike arcs up and over instead of cutting straight through
WIND_VIA = (0.6, -1.0, 0.2)   # direction (from the shoulder) the hand is raised through during the wind-up
WIND_TUCK = 0.12              # ... with the elbow tucked this much (m) on the way up

# Upper-leg extension ratio (hip-to-hock distance / thigh+shin length). Outside [F_SOFT, E_SOFT] the cannon
# swings about the planted fetlock so the fold (or the stretch) is shared by all the joints of the leg.
E_SOFT, E_MAX = 0.93, 0.998
F_SOFT, F_MIN = 0.92, 0.80

LEGS = {
    "FL": (["fore_upper.L", "fore_lower.L", "fore_cannon.L", "fore_hoof.L", "fore_toe.L"], 1.0),
    "FR": (["fore_upper.R", "fore_lower.R", "fore_cannon.R", "fore_hoof.R", "fore_toe.R"], 1.0),
    "HL": (["hind_thigh.L", "hind_shin.L", "hind_cannon.L", "hind_hoof.L", "hind_toe.L"], -1.0),
    "HR": (["hind_thigh.R", "hind_shin.R", "hind_cannon.R", "hind_hoof.R", "hind_toe.R"], -1.0),
}

# --------------------------------------------------------------------------- solver
class Solver:
    def __init__(self, rest, parent, order):
        self.rest, self.parent, self.order = rest, parent, order
        self.off = {}
        for b in order:
            p = parent[b]
            self.off[b] = rest[b] if p is None else xf_mul(xf_inv(rest[p]), rest[b])
        self.err = 0.0

    def pre(self, b):
        p = self.parent[b]
        return self.off[b] if p is None else xf_mul(self.pose[p], self.off[b])

    def put(self, b, Rb, loc=(0.0, 0.0, 0.0)):
        self.basis[b] = (Rb, list(loc))
        self.pose[b] = xf_mul(self.pre(b), (Rb, list(loc)))

    def delta(self, b, D):
        """Rotate bone b by D (armature axes, relative to its parent as posed)."""
        Rr = self.rest[b][0]
        self.put(b, m_mul(m_T(Rr), m_mul(D, Rr)))

    def aim(self, b, d):
        """Swing bone b so its length axis points along world direction d."""
        Rp = self.pre(b)[0]
        Q = rot_between(v_norm(m_col(Rp, 1)), v_norm(d))
        self.put(b, m_mul(m_T(Rp), m_mul(Q, Rp)))

    def length(self, b, child):
        return v_len(v_sub(self.rest[child][1], self.rest[b][1]))

    @staticmethod
    def two_bone(root, target, a, b, pole):
        v = v_sub(target, root)
        d = clamp(v_len(v), abs(a - b) + 0.02, (a + b) * 0.9995)
        n = v_norm(v)
        m = v_norm(v_sub(pole, v_mul(n, v_dot(pole, n))))
        ca = clamp((a * a + d * d - b * b) / (2 * a * d), -1.0, 1.0)
        sa = math.sqrt(max(0.0, 1.0 - ca * ca))
        joint = v_add(root, v_add(v_mul(n, a * ca), v_mul(m, a * sa)))
        return joint, v_add(root, v_mul(n, d))

    def arm(self, side, target, pole):
        up, lo = "arm_upper." + side, "arm_lower." + side
        hand, hend = "hand." + side, "hand_end." + side
        sh = self.pre(up)[1]
        elbow, wrist = self.two_bone(sh, target, self.length(up, lo), self.length(lo, hand), pole)
        self.aim(up, v_sub(elbow, sh))
        self.aim(lo, v_sub(wrist, elbow))
        self.put(hand, I3)
        self.put(hend, I3)

    def leg(self, names, pole_y, fet_off, gamma, delta, lifted):
        b1, b2, b3, hoof, toe = names
        hip = self.pre(b1)[1]
        f0, k0 = self.rest[hoof][1], self.rest[b3][1]
        fet = v_add(f0, fet_off)
        c0 = v_sub(f0, k0)
        l1, l2 = self.length(b1, b2), self.length(b2, b3)
        l12 = l1 + l2
        knee = lambda g: v_sub(fet, m_vec(rot_x(g), c0))
        dist = lambda g: v_len(v_sub(knee(g), hip))
        g = gamma
        r = dist(g) / l12
        want = None
        if r > E_SOFT:  # too stretched: swing the cannon towards the hip
            want = (E_SOFT + (E_MAX - E_SOFT) * (1.0 - math.exp(-(r - E_SOFT) / (E_MAX - E_SOFT)))) * l12
            better = lambda x, y: x < y
        elif r < F_SOFT and not lifted:  # too folded: swing the cannon away from the hip
            want = (F_SOFT - (F_SOFT - F_MIN) * (1.0 - math.exp(-(F_SOFT - r) / (F_SOFT - F_MIN)))) * l12
            better = lambda x, y: x > y
        if want is not None:
            sg = 1.0 if better(dist(g + 1e-3), dist(g - 1e-3)) else -1.0
            lo_, hi_ = 0.0, 1.3
            for _ in range(40):
                m1, m2 = lo_ + (hi_ - lo_) / 3, hi_ - (hi_ - lo_) / 3
                if better(dist(g + sg * m1), dist(g + sg * m2)):
                    hi_ = m2
                else:
                    lo_ = m1
            a = 0.5 * (lo_ + hi_)
            if better(dist(g + sg * a), want):
                lo_, hi_ = 0.0, a
                for _ in range(40):
                    mid = 0.5 * (lo_ + hi_)
                    if better(want, dist(g + sg * mid)):
                        lo_ = mid
                    else:
                        hi_ = mid
                a = 0.5 * (lo_ + hi_)
            g += sg * a
        kn = knee(g)
        joint, kn_real = self.two_bone(hip, kn, l1, l2, [0.0, pole_y, 0.0])
        self.aim(b1, v_sub(joint, hip))
        self.aim(b2, v_sub(kn_real, joint))
        self.aim(b3, v_sub(fet, kn_real))
        ph = self.pre(hoof)
        self.err = max(self.err, v_len(v_sub(ph[1], fet)))
        self.put(hoof, m_mul(m_T(ph[0]), m_mul(rot_x(delta), self.rest[hoof][0])))
        self.put(toe, I3)

    def frame(self, t):
        self.basis, self.pose = {}, {}
        rest = self.rest
        tb = tt = th = ta = t

        # horse body
        D = m_mul(rot_z(rad(par("pyaw", tb))), m_mul(rot_x(rad(par("ppitch", tb))), rot_y(rad(par("proll", tb)))))
        Rr = rest["pelvis"][0]
        d = [par("px", tb), par("py", tb), par("pz", tb)]
        self.put("pelvis", m_mul(m_T(Rr), m_mul(D, Rr)), m_vec(m_T(Rr), d))
        D = m_mul(rot_x(rad(par("sp_pitch", tb))), rot_z(rad(par("sp_yaw", tb))))
        for b in ("spine1", "spine2", "spine3"):
            self.delta(b, D)

        # human torso, neck, head
        D = m_mul(rot_x(rad(par("to_pitch", tt))), m_mul(rot_y(rad(par("to_roll", tt))), rot_z(rad(par("to_yaw", tt)))))
        for b in ("torso1", "torso2", "torso3"):
            self.delta(b, D)
        D = m_mul(rot_x(rad(par("nk_pitch", th))), m_mul(rot_y(rad(par("nk_roll", th))), rot_z(rad(par("nk_yaw", th)))))
        for b in ("neck1", "neck2", "head"):
            self.delta(b, D)
        self.put("head_end", I3)

        # arms
        chest = xf_mul(self.pose["torso3"], xf_inv(rest["torso3"]))
        front = xf_mul(self.pose["spine3"], xf_inv(rest["spine3"]))
        self.delta("clavicle.L", m_mul(rot_y(rad(par("clL_y", t))), rot_z(rad(par("clL_z", t)))))
        w = par("aL_w", t)
        pa, pb, u = segment("armL", t)
        if pa is S and pb is W:
            # raise the hand on an arc around the shoulder (forward-out, up, then back), not straight through it
            sh0 = rest["arm_upper.L"][1]
            a, b = v_sub(S["aL_c"], sh0), v_sub(W["aL_c"], sh0)
            na, nb, nc = v_norm(a), v_norm(b), v_norm(WIND_VIA)
            dirn = v_add(v_add(v_mul(na, (1 - u) ** 2), v_mul(nc, 2 * u * (1 - u))), v_mul(nb, u * u))
            reach = v_len(a) + (v_len(b) - v_len(a)) * u - WIND_TUCK * 4.0 * u * (1.0 - u)
            tgt_c = v_add(sh0, v_mul(v_norm(dirn), reach))
        else:
            tgt_c = par("aL_c", t)
        tgt = v_lerp(xf_pt(chest, tgt_c), xf_pt(front, par("aL_s", t)), w)
        if pa is W and pb is H:
            tgt = v_add(tgt, v_mul(BULGE, 4.0 * u * (1.0 - u)))
        self.arm("L", tgt, m_vec(chest[0], par("aL_p", t)))
        self.delta("clavicle.R", m_mul(rot_y(rad(par("clR_y", ta))), rot_z(rad(par("clR_z", ta)))))
        tgt = v_lerp(xf_pt(chest, par("aR_c", ta)), xf_pt(front, par("aR_s", ta)), par("aR_w", ta))
        self.arm("R", tgt, m_vec(chest[0], par("aR_p", ta)))

        # tail, each joint a little later than the one before
        for i, b in enumerate(("tail1", "tail2", "tail3", "tail4")):
            tl = t - LAG_TAIL - 0.6 * i
            self.delta(b, m_mul(rot_x(rad(par("tl_pitch", tl))), rot_z(rad(par("tl_yaw", tl)))))
        self.put("tail_end", I3)

        # legs: hooves stay planted where they stand in the rest pose, except the stomping right fore
        for key, (names, pole_y) in LEGS.items():
            h = lift_fr(t) if key == "FR" else 0.0
            sh = smooth(h)
            self.leg(names, pole_y, [0.0, LIFT_Y * h, LIFT_Z * h], rad(LIFT_GAMMA) * sh, rad(LIFT_DELTA) * sh, key == "FR")
        return self.basis

def solve_all(rest, parent, order):
    sv = Solver(rest, parent, order)
    frames = []
    for i in range(N + 1):
        basis = sv.frame(float(i))
        frames.append({b: (quat_from(basis[b][0]), basis[b][1]) for b in order})
    # keep quaternion signs continuous, and close the loop exactly
    for i in range(1, N + 1):
        for b in order:
            q, loc = frames[i][b]
            if sum(x * y for x, y in zip(q, frames[i - 1][b][0])) < 0:
                frames[i][b] = ([-x for x in q], loc)
    frames[N] = dict(frames[0])
    return frames, sv

# --------------------------------------------------------------------------- Blender side
def main():
    rig = bpy.data.objects["rig"]
    bones = rig.data.bones
    order = [b.name for b in bones]
    parent = {b.name: (b.parent.name if b.parent else None) for b in bones}
    rest = {}
    for b in bones:
        m = b.matrix_local
        rest[b.name] = ([[m[i][j] for j in range(3)] for i in range(3)], [m[0][3], m[1][3], m[2][3]])

    frames, sv = solve_all(rest, parent, order)

    scene = bpy.context.scene
    scene.render.fps = 24
    scene.frame_start, scene.frame_end = 1, N

    old = bpy.data.actions.get(ACTION_NAME)
    if old is not None:
        bpy.data.actions.remove(old)
    act = bpy.data.actions.new(ACTION_NAME)
    act.use_fake_user = True
    if rig.animation_data is None:
        rig.animation_data_create()
    rig.animation_data.action = act

    def curve(path, index, group, values):
        fc = act.fcurves.new(path, index=index, action_group=group)
        fc.keyframe_points.add(len(values))
        co = []
        for i, v in enumerate(values):
            co += [float(i + 1), v]
        fc.keyframe_points.foreach_set("co", co)
        for kp in fc.keyframe_points:
            kp.interpolation = 'LINEAR'
        fc.update()

    for b in order:
        rig.pose.bones[b].rotation_mode = 'QUATERNION'
        base = 'pose.bones["%s"].' % b
        for k in range(4):
            curve(base + "rotation_quaternion", k, b, [fr[b][0][k] for fr in frames])
        if b == "pelvis":
            for k in range(3):
                curve(base + "location", k, b, [fr[b][1][k] for fr in frames])

    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    act["speed_mps"] = 0.0
    scene.frame_set(1)
    print("attack: %d frames keyed, worst planted-hoof IK miss %.5f m" % (N + 1, sv.err))

if bpy is not None:
    main()
