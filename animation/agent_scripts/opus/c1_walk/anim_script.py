# Hexapod walk cycle (alternating tripod) for criatura-1.
# Run:  blender -b rig.blend -P anim_script.py
#
# The motion is computed procedurally in pure Python: periodic body motion, world-planted foot targets,
# an analytic/Newton leg solver (coxa yaw + coxa/femur/tibia/tarsus hinges), then every pose-bone transform
# is written as keyframes (location + quaternion) on ONE action "walk". No constraints or helpers are left.
import math

ACTION_NAME = "walk"
FPS = 24
N = 32                     # cycle length in frames; frame 1+N == frame 1
DUTY = 0.56                # stance fraction per leg (tripod overlap -> short 6-leg support phases)
SWEEP = 0.24               # foot sweep relative to body during stance
STRIDE = SWEEP / DUTY      # metres travelled per cycle
SPEED = STRIDE / (N / FPS)  # m/s, declared in action["speed_mps"]
LIFT = 0.12                # peak foot lift (m)
UP, DOWN = 0.32, 0.36      # fractions of the swing used to lift / to set the foot down (C2 ramps)
HOLD0, HOLD1 = 0.15, 0.17  # swing fractions at start/end with no horizontal motion in the world
DROP = 0.06               # body lowered by this much (legs are near full extension at rest)
FOOT_CLEAR = 0.003         # planted feet sit this much above their rest height

# leg -> (chain coxa..toe, phase offset in cycle, neutral foot shift (dx, dy)); tripods L1-R2-L3 / R1-L2-R3,
# hind leg leads slightly inside each tripod (back-to-front metachronal lag)
LEGS = {
    "L1": (["coxa_front.L", "femur_front.L", "tibia_front.L", "tarsus_front.L", "foot_front.L", "toe_front.L"], 0.04, (0.0, 0.0)),
    "R2": (["coxa_mid.R", "femur_mid.R", "tibia_mid.R", "tarsus_mid.R", "foot_mid.R", "toe_mid.R"], 0.02, (0.0, 0.0)),
    "L3": (["coxa_back.L", "femur_back.L", "tibia_back.L", "tarsus_back.L", "foot_back.L", "toe_back.L"], 0.00, (0.0, -0.02)),
    "R1": (["coxa_front.R", "femur_front.R", "tibia_front.R", "tarsus_front.R", "foot_front.R", "toe_front.R"], 0.54, (0.0, 0.04)),
    "L2": (["coxa_mid.L", "femur_mid.L", "tibia_mid.L", "tarsus_mid.L", "foot_mid.L", "toe_mid.L"], 0.52, (0.0, 0.0)),
    "R3": (["coxa_back.R", "femur_back.R", "tibia_back.R", "tarsus_back.R", "foot_back.R", "toe_back.R"], 0.50, (0.0, 0.0)),
}
K_COXA = 0.25    # coxa hinge share of the femur hinge
K_TARSUS = -0.35  # tarsus counter-bend share of the knee hinge
TWO_PI = 2.0 * math.pi


# ---------------------------------------------------------------- tiny 4x4 / vector helpers (pure python)
def mmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def minv(M):  # rigid transform inverse
    R = [[M[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(R[i][k] * M[k][3] for k in range(3)) for i in range(3)]
    return [R[0] + [t[0]], R[1] + [t[1]], R[2] + [t[2]], [0.0, 0.0, 0.0, 1.0]]


def mpt(M, p):
    return [M[i][0] * p[0] + M[i][1] * p[1] + M[i][2] * p[2] + M[i][3] for i in range(3)]


def mdir(M, v):
    return [M[i][0] * v[0] + M[i][1] * v[1] + M[i][2] * v[2] for i in range(3)]


def ident():
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def trans(t):
    M = ident()
    M[0][3], M[1][3], M[2][3] = t
    return M


def rot(axis, ang):
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / n, y / n, z / n
    c, s = math.cos(ang), math.sin(ang)
    C = 1.0 - c
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s, 0.0],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s, 0.0],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C, 0.0],
            [0.0, 0.0, 0.0, 1.0]]


def about(p, R):  # rotate R about point p
    return mmul(trans(p), mmul(R, trans([-p[0], -p[1], -p[2]])))


def euler_zyx(yaw, roll, pitch):  # yaw about Z, roll about Y (forward axis), pitch about X
    return mmul(rot((0, 0, 1), yaw), mmul(rot((0, 1, 0), roll), rot((1, 0, 0), pitch)))


def sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def add(a, b):
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]


def scl(a, s):
    return [a[0] * s, a[1] * s, a[2] * s]


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def smoother(x):
    x = min(1.0, max(0.0, x))
    return x * x * x * (x * (x * 6.0 - 15.0) + 10.0)


# ---------------------------------------------------------------- leg solver
def rot2(v, a):
    c, s = math.cos(a), math.sin(a)
    return (v[0] * c - v[1] * s, v[0] * s + v[1] * c)


def fk2(pts, al, be):
    th0, ga = K_COXA * al, K_TARSUS * be
    q = list(pts)
    for j, (piv, ang) in enumerate(((0, th0), (1, al), (2, be), (3, ga))):
        c = q[piv]
        for i in range(piv + 1, 5):
            d = rot2((q[i][0] - c[0], q[i][1] - c[1]), ang)
            q[i] = (c[0] + d[0], c[1] + d[1])
    return q, [th0, th0 + al, th0 + al + be, th0 + al + be + ga]


def solve2(pts, t):
    al = be = 0.0
    for _ in range(60):
        q, cum = fk2(pts, al, be)
        rx, ry = t[0] - q[4][0], t[1] - q[4][1]
        if rx * rx + ry * ry < 1e-16:
            break

        def perp(i):
            return (-(q[4][1] - q[i][1]), q[4][0] - q[i][0])
        p0, p1, p2, p3 = perp(0), perp(1), perp(2), perp(3)
        ja = (K_COXA * p0[0] + p1[0], K_COXA * p0[1] + p1[1])
        jb = (p2[0] + K_TARSUS * p3[0], p2[1] + K_TARSUS * p3[1])
        lam = 1e-7
        a11 = ja[0] * ja[0] + ja[1] * ja[1] + lam
        a22 = jb[0] * jb[0] + jb[1] * jb[1] + lam
        a12 = ja[0] * jb[0] + ja[1] * jb[1]
        g1 = ja[0] * rx + ja[1] * ry
        g2 = jb[0] * rx + jb[1] * ry
        det = a11 * a22 - a12 * a12
        da = (a22 * g1 - a12 * g2) / det
        db = (a11 * g2 - a12 * g1) / det
        m = max(abs(da), abs(db))
        if m > 0.25:
            da, db = da * 0.25 / m, db * 0.25 / m
        al += da
        be += db
    q, cum = fk2(pts, al, be)
    err = math.hypot(t[0] - q[4][0], t[1] - q[4][1])
    return q, cum, err, al, be


def solve_leg(P, T):
    """P: rest points [coxa head, femur head, tibia head, tarsus head, tarsus tail] (rest space of the parent).
    T: target for the tarsus tail (same space). Returns absolute rest-space transforms for coxa..tarsus."""
    P0 = P[0]
    r = sub(P[4], P0)
    d = sub(T, P0)
    az_t = math.atan2(d[1], d[0])
    psi = az_t - math.atan2(r[1], r[0])
    Rz = rot((0, 0, 1), psi)
    u = [math.cos(az_t), math.sin(az_t), 0.0]
    z = [0.0, 0.0, 1.0]
    w = cross(z, u)
    Py = [add(P0, mdir(Rz, sub(p, P0))) for p in P]
    pts = [(dot(sub(p, P0), u), dot(sub(p, P0), z)) for p in Py]
    wc = [dot(sub(p, P0), w) for p in Py]
    t2 = (dot(d, u), dot(d, z))
    q, cum, err, al, be = solve2(pts, t2)
    newP = [add(P0, add(add(scl(u, q[i][0]), scl(z, q[i][1])), scl(w, wc[i]))) for i in range(5)]
    n = cross(u, z)
    A = []
    for b in range(4):
        Q = mmul(rot(n, cum[b]), Rz)
        A.append(mmul(trans(newP[b]), mmul(Q, trans([-P[b][0], -P[b][1], -P[b][2]]))))
    # knee interior bend (femur vs tibia direction, in the leg plane) for diagnostics
    def ang(i, j):
        return math.atan2(q[j][1] - q[i][1], q[j][0] - q[i][0])
    knee = math.degrees(ang(2, 3) - ang(1, 2))
    return A, newP, err, knee


# ---------------------------------------------------------------- gait
def leg_target(neutral, off, phi, side):
    """Foot (tarsus tail) target in armature space at cycle phase phi, plus a contact flag."""
    p = (phi - off) % 1.0
    sw = 1.0 - DUTY
    x, y, z = neutral
    if p >= sw:  # stance: foot fixed in the world, slides back in the in-place frame
        k = (p - sw) / DUTY
        return [x, y - SWEEP / 2 + SWEEP * k, z], True
    s = p / sw
    # world-space swing: lift with no horizontal motion, travel one stride, then set down vertically
    g = smoother((s - HOLD0) / (1.0 - HOLD0 - HOLD1))
    t_sw = s * sw * N / FPS
    yy = y + SWEEP / 2 - STRIDE * g + SPEED * t_sw
    h = LIFT * smoother(s / UP) * smoother((1.0 - s) / DOWN) * (0.88 + 0.12 * math.sin(math.pi * s))
    xx = x + side * 0.02 * math.sin(math.pi * g)
    return [xx, yy, z + h], False


def body_motion(phi):
    """Thorax (root) delta transform in armature space."""
    a = TWO_PI * phi
    sway = 0.008 * math.cos(a - TWO_PI * 0.72)
    bob = 0.009 * math.cos(2 * a - 2 * TWO_PI * 0.22)
    roll = math.radians(1.2) * math.cos(a - TWO_PI * 0.72)
    yaw = math.radians(1.6) * math.sin(a - TWO_PI * 0.72)
    pitch = math.radians(0.6) * math.cos(2 * a - 2 * TWO_PI * 0.30)
    pivot = [0.0, 0.0, 0.85]
    D = mmul(trans([sway, 0.0, -DROP + bob]), about(pivot, euler_zyx(yaw, roll, pitch)))
    return D, yaw


def local_rot(name, phi, yaw):
    """Extra rotation (rest-space axes, about the bone's rest head) for non-leg bones, or None."""
    a = TWO_PI * phi
    if name == "neck":
        return euler_zyx(-0.6 * yaw, math.radians(0.8) * math.sin(a - 1.0), math.radians(1.5) * math.cos(2 * a - 2.2))
    if name == "head":
        return euler_zyx(-0.3 * yaw + math.radians(2.0) * math.sin(a - 0.6), 0.0, math.radians(1.8) * math.cos(2 * a - 2.9))
    if name.startswith("abdomen_"):
        k = int(name[-1])
        return euler_zyx(math.radians(1.0 + 0.5 * k) * math.sin(a - TWO_PI * 0.72 - 0.5 * k), 0.0,
                         math.radians(0.8 + 0.4 * k) * math.cos(2 * a - 2 * TWO_PI * 0.22 - 0.6 * k))
    if name.startswith("antenna_"):
        k = int(name.split("_")[1][0])
        sgn = 1.0 if name.endswith(".L") else -1.0
        ph = 0.0 if sgn > 0 else 0.9
        return euler_zyx(sgn * math.radians(2.0 + 0.6 * k) * math.sin(a - 0.45 * k + ph), 0.0,
                         math.radians(1.5 + 0.8 * k) * math.cos(2 * a - 2.6 - 0.55 * k + ph))
    if name.startswith("mandible_1"):
        sgn = 1.0 if name.endswith(".L") else -1.0
        return rot((0, 0, 1), sgn * math.radians(5.0) * (0.5 + 0.5 * math.sin(2 * a)))
    return None


def compute(rest):
    """rest: {name: (matrix_local 4x4 list, parent name or None, length)}.
    Returns (frames, info): frames[f-1] = {name: armature-space pose matrix} for f = 1..N+1."""
    order = []
    seen = set()

    def visit(n):
        if n in seen:
            return
        par = rest[n][1]
        if par:
            visit(par)
        seen.add(n)
        order.append(n)
    for n in rest:
        visit(n)
    head = {n: [rest[n][0][i][3] for i in range(3)] for n in rest}
    tail = {n: mpt(rest[n][0], [0.0, rest[n][2], 0.0]) for n in rest}
    leg_of = {}
    for leg, (chain, off, shift) in LEGS.items():
        for b in chain:
            leg_of[b] = leg
    info = {"targets": {l: [] for l in LEGS}, "contact": {l: [] for l in LEGS}, "err": 0.0,
            "knee": {l: [] for l in LEGS}}
    frames = []
    for f in range(1, N + 1):
        phi = (f - 1) / N
        Dthor, yaw = body_motion(phi)
        D = {}
        M = {}
        for n in order:
            if n in leg_of:
                continue
            par = rest[n][1]
            Dp = D[par] if par else Dthor if n == "thorax" else ident()
            if n == "thorax":
                D[n] = Dthor
            else:
                R = local_rot(n, phi, yaw)
                D[n] = mmul(Dp, about(head[n], R)) if R else Dp
            M[n] = mmul(D[n], rest[n][0])
        for leg, (chain, off, shift) in LEGS.items():
            side = 1.0 if leg[0] == "L" else -1.0
            tars = chain[3]
            neutral = [tail[tars][0] + shift[0], tail[tars][1] + shift[1], tail[tars][2] + FOOT_CLEAR]
            T, con = leg_target(neutral, off, phi, side)
            info["targets"][leg].append(T)
            info["contact"][leg].append(con)
            Dp = D[rest[chain[0]][1]]
            Tl = mpt(minv(Dp), T)
            P = [head[chain[0]], head[chain[1]], head[chain[2]], head[chain[3]], tail[chain[3]]]
            A, newP, err, knee = solve_leg(P, Tl)
            info["err"] = max(info["err"], err)
            info["knee"][leg].append(knee)
            for b in range(4):
                M[chain[b]] = mmul(Dp, mmul(A[b], rest[chain[b]][0]))
            # foot keeps its rest orientation in armature space (= fixed in the world while planted)
            Rf = [row[:] for row in rest[chain[4]][0]]
            Rf[0][3], Rf[1][3], Rf[2][3] = T
            M[chain[4]] = Rf
            M[chain[5]] = mmul(Rf, mmul(minv(rest[chain[4]][0]), rest[chain[5]][0]))
        frames.append(M)
    frames.append(frames[0])  # loop closure: frame 1+N is frame 1
    return frames, info


# ---------------------------------------------------------------- Blender side
def apply_in_blender():
    import bpy
    from mathutils import Matrix

    scn = bpy.context.scene
    scn.render.fps = FPS
    scn.render.fps_base = 1.0
    rig = bpy.data.objects["rig"]
    bones = rig.data.bones
    rest = {b.name: ([list(r) for r in b.matrix_local], b.parent.name if b.parent else None, b.length) for b in bones}
    frames, info = compute(rest)
    print("WALK: N=%d speed=%.4f m/s  max IK err=%.2e m" % (N, SPEED, info["err"]))

    if rig.animation_data is None:
        rig.animation_data_create()
    old = bpy.data.actions.get(ACTION_NAME)
    if old:
        bpy.data.actions.remove(old)
    act = bpy.data.actions.new(ACTION_NAME)
    act.use_fake_user = True
    rig.animation_data.action = act
    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    act["speed_mps"] = SPEED
    scn.frame_start = 1
    scn.frame_end = N

    restM = {n: Matrix(rest[n][0]) for n in rest}
    for pb in rig.pose.bones:
        pb.rotation_mode = "QUATERNION"
    for b in bones:
        n = b.name
        par = rest[n][1]
        locs, quats = [], []
        prevq = None
        for M in frames:
            Mb = Matrix(M[n])
            if par:
                basis = restM[n].inverted() @ restM[par] @ Matrix(M[par]).inverted() @ Mb
            else:
                basis = restM[n].inverted() @ Mb
            loc, q, sc = basis.decompose()
            if prevq is not None and prevq.dot(q) < 0.0:
                q.negate()
            prevq = q
            locs.append(loc)
            quats.append(q)
        quats[-1] = quats[0].copy()
        locs[-1] = locs[0].copy()
        grp = act.groups.new(n)
        for path, vals, size in (("location", locs, 3), ("rotation_quaternion", quats, 4)):
            for i in range(size):
                fc = act.fcurves.new('pose.bones["%s"].%s' % (n, path), index=i, action_group=n)
                fc.keyframe_points.add(len(frames))
                co = []
                for k, v in enumerate(vals):
                    co += [float(k + 1), float(v[i])]
                fc.keyframe_points.foreach_set("co", co)
                for kp in fc.keyframe_points:
                    kp.interpolation = "LINEAR"
                fc.update()

    # self-check: evaluated pose must match the computed matrices
    worst = 0.0
    for f in (1, 1 + N // 3, 1 + N // 2, N, N + 1):
        scn.frame_set(f)
        M = frames[f - 1]
        for pb in rig.pose.bones:
            E = pb.matrix
            C = M[pb.name]
            for i in range(3):
                worst = max(worst, abs(E[i][3] - C[i][3]))
    scn.frame_set(1)
    print("WALK: action '%s' frames 1..%d, speed_mps=%.4f, self-check max pos err=%.2e m"
          % (act.name, 1 + N, SPEED, worst))


if __name__ == "__main__":
    try:
        import bpy  # noqa: F401
        HAVE_BPY = True
    except ImportError:
        HAVE_BPY = False
    if HAVE_BPY:
        apply_in_blender()
