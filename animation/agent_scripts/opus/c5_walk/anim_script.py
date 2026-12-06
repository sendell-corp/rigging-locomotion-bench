# Walk cycle for criatura-5 (brute gorilla, knuckle-walker).
# Blender 4.2:  blender -b rig.blend -P anim_script.py
# Everything is computed procedurally (analytic two-bone IK + FK) and written directly as pose-bone
# keyframes on one Action called "walk". No constraints, drivers or helper objects are left behind.
import math
import os

try:
    import bpy
    HAVE_BPY = True
except ImportError:  # local dry run (math checks only)
    HAVE_BPY = False

ACTION_NAME = "walk"
FPS = 24
N = 32                      # frames per cycle (1.333 s)
SPEED = 0.50                # m/s, declared stride speed
DUTY = 0.75                 # stance fraction of each limb
T_CYCLE = N / FPS
STRIDE = SPEED * T_CYCLE    # world distance per cycle
STANCE = SPEED * DUTY * T_CYCLE  # distance a planted limb travels backwards relative to the body

# touchdown phase of every limb: lateral-sequence four-beat walk (LH, LF, RH, RF)
TD = {"LH": 0.0, "LF": 0.25, "RH": 0.5, "RF": 0.75}

# body tuning
PELVIS_DROP = 0.09          # pelvis lowered (legs get slack, knees bend)
PELVIS_TILT = -0.09         # constant roll: right leg of this rig is shorter, its hip sits a bit lower
BOB_SHIFT = 0.1            # phase shift of the pelvis vault
PELVIS_BOB = 0.03           # vertical vault of the pelvis (2x per cycle)
ARM_REACH = 0.975           # arm extension (shoulder-wrist / arm length) kept during stance
SHOULDER_DIP = 0.025        # shoulder relaxes during the arm's swing
PELVIS_YAW = 0.09           # rad
PELVIS_ROLL = 0.035
CHEST_YAW = 0.06
CHEST_ROLL = 0.03
SWAY_X = 0.018              # lateral sway of the body
CLAV_PROT = 0.12            # rad clavicle protraction / retraction

# limb tuning: stance-centre shift of the planted tip relative to its rest position (object Y)
LIMB_CFG = {
    "LH": dict(kind="leg", side=1, upper="thigh.L", lower="shin.L", end="foot.L", tip="toe.L",
               dy=-0.12, dx=0.0, lift=0.09, roll=0.25),
    "RH": dict(kind="leg", side=-1, upper="thigh.R", lower="shin.R", end="foot.R", tip="toe.R",
               dy=0.22, dx=0.04, lift=0.09, roll=0.25),
    "LF": dict(kind="arm", side=1, clav="clavicle.L", upper="upper_arm.L", lower="forearm.L", end="hand.L",
               tip="fingers.L", dy=0.30, dx=0.0, lift=0.15, roll=0.5, curl=0.4),
    "RF": dict(kind="arm", side=-1, clav="clavicle.R", upper="upper_arm.R", lower="forearm.R", end="hand.R",
               tip="fingers.R", dy=0.30, dx=0.0, lift=0.15, roll=0.5, curl=0.4),
}


# ----------------------------------------------------------------------------------------------
# tiny linear algebra (pure python so the same code can be checked outside Blender)
def vadd(a, b): return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
def vsub(a, b): return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
def vmul(a, s): return [a[0] * s, a[1] * s, a[2] * s]
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
def length(a): return math.sqrt(dot(a, a))
def norm(a):
    l = length(a)
    return [a[0] / l, a[1] / l, a[2] / l]
def mmul(A, B): return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
def mT(A): return [[A[j][i] for j in range(3)] for i in range(3)]
def mv(A, v): return [dot(A[0], v), dot(A[1], v), dot(A[2], v)]
I3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]
def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, 0, s], [0, 1, 0], [-s, 0, c]]
def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]
def cols(a, b, c): return [[a[0], b[0], c[0]], [a[1], b[1], c[1]], [a[2], b[2], c[2]]]


class Xf:
    """rigid transform p -> R p + t"""
    def __init__(self, R=None, t=None):
        self.R = R if R is not None else I3
        self.t = t if t is not None else [0.0, 0.0, 0.0]
    def __matmul__(self, o): return Xf(mmul(self.R, o.R), vadd(mv(self.R, o.t), self.t))
    def ap(self, p): return vadd(mv(self.R, p), self.t)
    def inv(self):
        RT = mT(self.R)
        return Xf(RT, vmul(mv(RT, self.t), -1.0))
def trans(t): return Xf(I3, list(t))
def rot_about(p, R): return Xf(R, vsub(p, mv(R, p)))


def mat_to_quat(m):
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s]
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        q = [(m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s]
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        q = [(m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s]
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        q = [(m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s]
    l = math.sqrt(sum(c * c for c in q))
    return [c / l for c in q]


def quat_to_mat(q):
    w, x, y, z = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def rslerp(A, B, t):
    """interpolate two rotation matrices"""
    qa, qb = mat_to_quat(A), mat_to_quat(B)
    d = sum(a * b for a, b in zip(qa, qb))
    if d < 0:
        qb, d = [-c for c in qb], -d
    if d > 0.9995:
        q = [a + (b - a) * t for a, b in zip(qa, qb)]
    else:
        th = math.acos(d)
        sa, sb = math.sin((1 - t) * th) / math.sin(th), math.sin(t * th) / math.sin(th)
        q = [a * sa + b * sb for a, b in zip(qa, qb)]
    l = math.sqrt(sum(c * c for c in q))
    return quat_to_mat([c / l for c in q])


# ----------------------------------------------------------------------------------------------
# rest data of the rig
def load_rest():
    rest = {}
    if HAVE_BPY:
        rig = bpy.data.objects["rig"]
        for b in rig.data.bones:
            m = b.matrix_local
            rest[b.name] = dict(parent=b.parent.name if b.parent else None,
                                R=[[m[i][j] for j in range(3)] for i in range(3)],
                                head=list(b.head_local), tail=list(b.tail_local))
    else:
        import json
        d = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "inspect_out.json")))
        for n, b in d["bones"].items():
            m = b["ml"]
            R = [[m[i][j] for j in range(3)] for i in range(3)]
            # re-orthonormalise the rounded matrix
            y = norm([R[0][1], R[1][1], R[2][1]])
            x = norm([R[0][0], R[1][0], R[2][0]])
            z = norm(cross(x, y))
            x = cross(y, z)
            rest[n] = dict(parent=b["parent"], R=cols(x, y, z), head=b["head"], tail=b["tail"])
    for n, b in rest.items():
        b["X"] = Xf(b["R"], b["head"])
        b["len"] = length(vsub(b["tail"], b["head"]))
    return rest


REST = load_rest()
ORDER = []  # parents before children
def _order():
    left = list(REST.keys())
    while left:
        for n in list(left):
            p = REST[n]["parent"]
            if p is None or p in ORDER:
                ORDER.append(n)
                left.remove(n)
_order()


# ----------------------------------------------------------------------------------------------
# timing helpers
def smooth(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3 - 2 * u)


def fourier1(fn, n=720):
    """first harmonic of a periodic function on [0,1) -> (a, b) with fn ~ a cos + b sin"""
    a = b = 0.0
    for i in range(n):
        x = i / n
        v = fn(x)
        a += v * math.cos(2 * math.pi * x)
        b += v * math.sin(2 * math.pi * x)
    return 2 * a / n, 2 * b / n


def swing_E(w):  # horizontal progress of the swing (world frame), holds at both ends
    return smooth((w - 0.12) / (0.86 - 0.12))


def swing_lift(w):  # smooth bell: gentle lift-off, soft (decelerating) landing
    u = min(1.0, max(0.0, (w - 0.03) / 0.97))
    return math.sin(math.pi * u) ** 2


def swing_roll(w):  # heel/wrist peel about the tip, then back to flat before landing
    if w < 0.45:
        return smooth(w / 0.45)
    return 1.0 - smooth((w - 0.45) / 0.35)


def fore_aft_raw(p):
    """+1 = tip fully forward (touchdown), -1 = fully back (lift-off)"""
    if p < DUTY:
        return 1.0 - 2.0 * p / DUTY
    return -1.0 + 2.0 * swing_E((p - DUTY) / (1 - DUTY))


_FA = fourier1(fore_aft_raw)
_FA_amp = math.hypot(*_FA)
def fore_aft(p):
    return (_FA[0] * math.cos(2 * math.pi * p) + _FA[1] * math.sin(2 * math.pi * p)) / _FA_amp


def limb_phase(name, ph):
    return (ph - TD[name]) % 1.0


# ----------------------------------------------------------------------------------------------
def limb_tip(name, ph):
    """object-space tip position, rigid pitch of end+tip about the tip, extra curl of the tip bone"""
    c = LIMB_CFG[name]
    tip_rest = REST[c["tip"]]["tail"]
    yc = tip_rest[1] + c["dy"]
    p = limb_phase(name, ph)
    x = tip_rest[0] + c["dx"]
    if p < DUTY:
        s = p / DUTY
        y = yc - STANCE / 2 + STANCE * s
        return [x, y, tip_rest[2]], 0.0, 0.0, True
    w = (p - DUTY) / (1 - DUTY)
    y_lo = yc + STANCE / 2
    y = y_lo - STRIDE * swing_E(w) + (STRIDE - STANCE) * w
    z = tip_rest[2] + c["lift"] * swing_lift(w)
    pitch = c["roll"] * swing_roll(w)
    curl = c.get("curl", 0.0) * math.sin(math.pi * min(1.0, max(0.0, (w - 0.15) / 0.65))) ** 2
    return [x, y, z], pitch, curl, False


def two_bone(S, W, a, b, pole):
    d = vsub(W, S)
    dist = length(d)
    dn = vmul(d, 1.0 / dist)
    dc = min(dist, (a + b) * 0.99995)
    ca = (a * a + dc * dc - b * b) / (2 * a * dc)
    sa = math.sqrt(max(0.0, 1 - ca * ca))
    u = norm(vsub(pole, vmul(dn, dot(pole, dn))))
    E = vadd(S, vadd(vmul(dn, a * ca), vmul(u, a * sa)))
    return E, dn, u, dist / (a + b)


def frame_of(d, n):
    return cols(d, n, cross(d, n))


def ik_rest_info(upper, lower):
    S = REST[upper]["head"]
    E = REST[lower]["head"]
    W = REST[lower]["tail"]
    d = norm(vsub(W, S))
    u = norm(vsub(vsub(E, S), vmul(d, dot(vsub(E, S), d))))
    n = norm(cross(d, u))
    return dict(u=u, n=n, du=norm(vsub(E, S)), dl=norm(vsub(W, E)),
                a=length(vsub(E, S)), b=length(vsub(W, E)))


IKREST = {k: ik_rest_info(c["upper"], c["lower"]) for k, c in LIMB_CFG.items()}


def wrist_planned(name, p):
    """planned wrist (end-bone head) of a fore limb at stance phase p in [0, DUTY]"""
    c = LIMB_CFG[name]
    tip_rest = REST[c["tip"]]["tail"]
    y = tip_rest[1] + c["dy"] - STANCE / 2 + STANCE * (p / DUTY)
    return vadd(REST[c["end"]]["head"], [c["dx"], y - tip_rest[1], 0.0])


def shoulder_z_for(name, wrist, S):
    la = (IKREST[name]["a"] + IKREST[name]["b"]) * ARM_REACH
    dx, dy = S[0] - wrist[0], S[1] - wrist[1]
    return wrist[2] + math.sqrt(max(0.04, la * la - dx * dx - dy * dy))


def desired_shoulder_z(name, ph, S):
    p = limb_phase(name, ph)
    if p < DUTY:
        return shoulder_z_for(name, wrist_planned(name, p), S)
    w = (p - DUTY) / (1 - DUTY)
    z_lo = shoulder_z_for(name, wrist_planned(name, DUTY), S)
    z_td = shoulder_z_for(name, wrist_planned(name, 0.0), S)
    return z_lo + (z_td - z_lo) * smooth(w) - SHOULDER_DIP * math.sin(math.pi * w)


def pose_frame(ph):
    """armature-space pose transforms (Xf of the bone matrix) for every bone at cycle phase ph"""
    tw = 2 * math.pi
    P = {}
    D = {}  # world delta transforms (pose = D @ rest)

    def fk(name, Rworld_delta):
        """bone rotates about its own rest head; its delta = parent delta followed by own rotation"""
        b = REST[name]
        Dp = D[b["parent"]]
        Q = mmul(mT(Dp.R), Rworld_delta)
        D[name] = Dp @ rot_about(b["head"], Q)

    # ---- pelvis
    faLH, faRH = fore_aft(limb_phase("LH", ph)), fore_aft(limb_phase("RH", ph))
    faLF, faRF = fore_aft(limb_phase("LF", ph)), fore_aft(limb_phase("RF", ph))

    def swing_bump(name):
        p = limb_phase(name, ph)
        return math.sin(math.pi * (p - DUTY) / (1 - DUTY)) if p >= DUTY else 0.0

    yaw_p = PELVIS_YAW * (faRH - faLH) / 2
    roll_p = PELVIS_ROLL * (swing_bump("LH") - swing_bump("RH"))
    z_p = -PELVIS_DROP + PELVIS_BOB * math.cos(2 * tw * (ph - TD["LH"] - DUTY / 2 - BOB_SHIFT))
    # sway toward the side whose hind foot is planted
    x_p = SWAY_X * (swing_bump("RH") - swing_bump("LH"))
    Rp = mmul(Rz(yaw_p), Ry(roll_p + PELVIS_TILT))
    pivot = [0.0, 0.49, 1.04]
    D["root"] = trans([x_p, 0.0, z_p]) @ rot_about(pivot, Rp)

    # ---- chest + clavicles: yaw/roll from the fore limbs; chest pitch (mean) and clavicle raise
    # (difference) are solved so that each shoulder vaults over its planted hand (arm ~ARM_REACH extended)
    yaw_c = CHEST_YAW * (faRF - faLF) / 2
    roll_c = CHEST_ROLL * (swing_bump("LF") - swing_bump("RF"))
    spine = ["spine_1", "spine_2", "spine_3", "spine_4"]
    arms = ("LF", "RF")
    prot = {k: CLAV_PROT * fore_aft(limb_phase(k, ph)) for k in arms}
    raise_ = {k: 0.0 for k in arms}
    pitch = 0.0
    for it in range(7):
        Rc = mmul(Rz(yaw_c), mmul(Rx(pitch), Ry(roll_c)))
        for i, n in enumerate(spine):
            fk(n, rslerp(Rp, Rc, (i + 1) / 4.0))
        err = {}
        for k in arms:
            c = LIMB_CFG[k]
            fk(c["clav"], mmul(Rc, mmul(Rz(-c["side"] * prot[k]), Ry(-c["side"] * raise_[k]))))
            S = D[c["clav"]].ap(REST[c["upper"]]["head"])
            err[k] = S[2] - desired_shoulder_z(k, ph, S)
        lever = abs(S[1] - D["spine_1"].ap(REST["spine_1"]["head"])[1]) + 1e-6
        mean = (err["LF"] + err["RF"]) / 2
        pitch += mean / lever  # +pitch about X lowers the front
        for k in arms:
            raise_[k] = max(-0.2, min(0.2, raise_[k] - (err[k] - mean) / 0.36))
    # ---- neck / head: steady gaze, slight lagging nod, partial counter-yaw
    nod = 0.025 * math.cos(2 * tw * (ph - TD["LF"] - DUTY / 2 - 0.08))
    Rh = mmul(Rz(-0.3 * yaw_c), Rx(nod))
    fk("neck", rslerp(Rc, Rh, 0.5))
    fk("head", Rh)

    # ---- limbs
    ratios = {}
    for name, c in LIMB_CFG.items():
        side = c["side"]
        ir = IKREST[name]
        tip, pitch_e, curl, planted = limb_tip(name, ph)
        tip_rest = REST[c["tip"]]["tail"]
        De = trans(vsub(tip, tip_rest)) @ rot_about(tip_rest, Rx(pitch_e))
        Dt = De @ rot_about(REST[c["tip"]]["head"], Rx(curl))
        if c["kind"] == "arm":
            Dg = D[c["clav"]]
        else:
            Dg = D["root"]
        S = Dg.ap(REST[c["upper"]]["head"])
        W = De.ap(REST[c["end"]]["head"])
        pole = mv(Dg.R, ir["u"])
        E, dn, u, ratio = two_bone(S, W, ir["a"], ir["b"], pole)
        ratios[name] = ratio
        n_new = norm(cross(dn, u))
        Ru = mmul(frame_of(norm(vsub(E, S)), n_new), mT(frame_of(ir["du"], ir["n"])))
        Rl = mmul(frame_of(norm(vsub(W, E)), n_new), mT(frame_of(ir["dl"], ir["n"])))
        P[c["upper"]] = Xf(mmul(Ru, REST[c["upper"]]["R"]), S)
        P[c["lower"]] = Xf(mmul(Rl, REST[c["lower"]]["R"]), E)
        D[c["upper"]] = P[c["upper"]] @ REST[c["upper"]]["X"].inv()
        D[c["lower"]] = P[c["lower"]] @ REST[c["lower"]]["X"].inv()
        D[c["end"]] = De
        D[c["tip"]] = Dt
    for n in ORDER:
        if n not in P:
            P[n] = D[n] @ REST[n]["X"]
    return P, D, ratios


def to_basis(P):
    """pose (armature space) -> pose-bone local channels, exactly as Blender composes them"""
    out = {}
    for n in ORDER:
        b = REST[n]
        if b["parent"] is None:
            M = b["X"].inv() @ P[n]
        else:
            pp = b["parent"]
            M = (P[pp] @ REST[pp]["X"].inv() @ b["X"]).inv() @ P[n]
        out[n] = (M.t, mat_to_quat(M.R))
    return out


def all_frames():
    frames = []
    for f in range(1, N + 2):
        ph = ((f - 1) % N) / N
        P, D, r = pose_frame(ph)
        frames.append((f, to_basis(P), P, D, r))
    return frames


# ----------------------------------------------------------------------------------------------
def build_action():
    rig = bpy.data.objects["rig"]
    scn = bpy.context.scene
    scn.render.fps = FPS
    scn.render.fps_base = 1.0
    old = bpy.data.actions.get(ACTION_NAME)
    if old is not None:
        bpy.data.actions.remove(old)
    act = bpy.data.actions.new(ACTION_NAME)
    act.use_fake_user = True
    if rig.animation_data is None:
        rig.animation_data_create()
    rig.animation_data.action = act

    frames = all_frames()
    keys = {n: {"loc": [], "rot": []} for n in ORDER}
    prevq = {}
    for f, basis, P, D, r in frames:
        for n in ORDER:
            t, q = basis[n]
            if n in prevq and sum(a * b for a, b in zip(q, prevq[n])) < 0:
                q = [-c for c in q]
            prevq[n] = q
            keys[n]["loc"].append((f, t))
            keys[n]["rot"].append((f, q))
    # exact loop closure: last key = first key
    for n in ORDER:
        keys[n]["loc"][-1] = (N + 1, keys[n]["loc"][0][1])
        keys[n]["rot"][-1] = (N + 1, keys[n]["rot"][0][1])

    for n in ORDER:
        for path, data, size in (("location", keys[n]["loc"], 3), ("rotation_quaternion", keys[n]["rot"], 4)):
            dp = 'pose.bones["%s"].%s' % (n, path)
            for i in range(size):
                fc = act.fcurves.new(dp, index=i, action_group=n)
                fc.keyframe_points.add(len(data))
                for k, (f, v) in enumerate(data):
                    kp = fc.keyframe_points[k]
                    kp.co = (f, v[i])
                    kp.interpolation = 'LINEAR'
                fc.update()

    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    act["speed_mps"] = SPEED
    scn.frame_start = 1
    scn.frame_end = N
    scn.frame_set(1)
    print("walk: N=%d speed=%.3f m/s stride=%.3f m  max limb extension %s" % (
        N, SPEED, STRIDE, {k: round(max(fr[4][k] for fr in frames), 4) for k in LIMB_CFG}))


if HAVE_BPY:
    build_action()
