# Attack for the hexapod bug: rear back on the four hind legs (front legs lifted, mandibles open),
# then pounce forward-down: front legs slam back onto their spots and the head bites down between them.
# Legs are solved with a small analytic IK and everything is written as plain pose-bone keyframes.
# Run: blender -b rig.blend -P anim_script.py
import bpy, math, bisect
from mathutils import Matrix, Vector, Quaternion

N = 46                      # loop length in frames: frames 1..1+N, frame 1+N == frame 1
ACTION = "attack"
rig = bpy.data.objects["rig"]
scene = bpy.context.scene
scene.render.fps = 24
scene.frame_start = 1
scene.frame_end = N

LEGS = [(p, s) for p in ("front", "mid", "back") for s in ("L", "R")]
bones = rig.data.bones
rest = {b.name: b.matrix_local.copy() for b in bones}
rest_q = {n: m.to_quaternion() for n, m in rest.items()}
order = [b.name for b in bones]          # parents come before children


def pchip(keys):
    """Monotone cubic through (t, value) keys, flat at both ends."""
    xs = [k[0] for k in keys]
    ys = [k[1] for k in keys]
    n = len(xs)
    d = [(ys[i + 1] - ys[i]) / (xs[i + 1] - xs[i]) for i in range(n - 1)]
    m = [0.0] * n
    for i in range(1, n - 1):
        if d[i - 1] * d[i] > 0:
            w1 = 2 * (xs[i + 1] - xs[i]) + (xs[i] - xs[i - 1])
            w2 = (xs[i + 1] - xs[i]) + 2 * (xs[i] - xs[i - 1])
            m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i])

    def f(x):
        if x <= xs[0]:
            return ys[0]
        if x >= xs[-1]:
            return ys[-1]
        i = bisect.bisect_right(xs, x) - 1
        h = xs[i + 1] - xs[i]
        s = (x - xs[i]) / h
        s2, s3 = s * s, s * s * s
        return ((2 * s3 - 3 * s2 + 1) * ys[i] + (s3 - 2 * s2 + s) * h * m[i]
                + (-2 * s3 + 3 * s2) * ys[i + 1] + (s3 - s2) * h * m[i + 1])
    return f


# ---- timing (t = frame - 1) -------------------------------------------------------------------------
# 0-14 wind-up, 14-18 moving hold, 18-23 strike, 23-27 impact / follow-through, 27-42 recovery, 42-46 rest
ANT = pchip([(0, 0), (14, 1), (18, 1.06), (19, 1.0), (20, 0.84), (21, 0.57), (22, 0.29), (23, 0.08), (24, 0),
             (N, 0)])
HIT = pchip([(0, 0), (18, 0), (19, 0.03), (20, 0.14), (21, 0.36), (22, 0.63), (23, 0.88), (24, 0.99),
             (25.5, 1.04), (28, 0.97), (31, 0.82), (42, 0), (N, 0)])
LIFT_L = pchip([(0, 0), (5, 0), (13, 1), (19, 1), (20, 0.86), (21, 0.46), (22, 0), (N, 0)])
# the right front leg is almost straight at rest: it has to leave the ground before the body rocks back
LIFT_R = pchip([(0, 0), (2, 0), (10, 1), (19, 1), (20, 0.86), (21, 0.46), (22, 0), (N, 0)])
JAW = pchip([(0, 0), (9, 0.25), (16, 1), (21, 1.1), (24, 0.95), (26, -0.15), (29, -0.1), (35, 0), (N, 0)])
TAIL = pchip([(0, 0), (18, 0), (22, 0.2), (25, 1.0), (28, 0.4), (32, -0.15), (37, 0.05), (41, 0), (N, 0)])
ANTN = pchip([(0, 0), (7, -0.2), (14, 0.4), (19, 0.6), (22, 1.0), (26, -0.7), (31, 0.3), (36, -0.1),
              (41, 0), (N, 0)])

PIVOT = Vector((0.0, 0.05, 0.77))        # body pitches about a point between the mid and hind hips
# (wind-up amount, hit amount)
ROOT_Y = (0.15, -0.11)                   # +Y = backwards
ROOT_Z = (-0.04, -0.19)
ROOT_PITCH = (-12.0, 6.0)                # degrees about +X, positive = nose down
PRO = (-8.0, 10.0)
NECK = (-7.0, 10.0)
HEAD = (10.0, 8.0)                       # head keeps aiming at the target while the neck rears
ABD = (4.0, 0.0)
LIFT_H = {"L": 0.28, "R": 0.32}          # front toe lift (m)
LIFT_BACK = {"L": 0.08, "R": 0.14}       # front toe pulled back while lifted (m)
LIFT_OUT = 0.03
LIFT_PITCH = -28.0                       # tarsus tips up-forward while lifted


def mix(pair, t, lag=0.0):
    return pair[0] * ANT(t - lag) + pair[1] * HIT(t - lag)


def rx(deg):
    return Quaternion((1.0, 0.0, 0.0), math.radians(deg))


def mat(pos, quat):
    return Matrix.Translation(pos) @ quat.to_matrix().to_4x4()


# ---- legs: analytic IK (coxa aims the leg at the foot, femur + tibia close the distance) ---------------
pb = rig.pose.bones
foot_rest = {}
for p, s in LEGS:
    tar = bones["tarsus_%s.%s" % (p, s)]
    toe = bones["toe_%s.%s" % (p, s)]
    foot_rest[(p, s)] = (tar.head_local.copy(), toe.tail_local.copy())


def solve_leg(p, s, M, target):
    """Pose matrices of coxa / femur / tibia so that the tibia tail reaches `target` (the tarsus head)."""
    cn, fn, tn = ("%s_%s.%s" % (b, p, s) for b in ("coxa", "femur", "tibia"))
    par = bones[cn].parent.name
    X = M[par] @ rest[par].inverted()               # rigid motion of the body segment the leg hangs from
    c0, h0, k0 = bones[cn].head_local, bones[fn].head_local, bones[tn].head_local
    t0 = foot_rest[(p, s)][0]
    C = X @ c0
    q1 = (X @ t0 - C).rotation_difference(target - C)
    rc = q1 @ X.to_quaternion()
    H = C + q1 @ (X @ h0 - C)
    K1 = C + q1 @ (X @ k0 - C)
    E1 = C + q1 @ (X @ t0 - C)
    l1, l2 = (k0 - h0).length, (t0 - k0).length
    v = target - H
    D = v.length
    Dc = min(max(D, abs(l1 - l2) + 1e-4), l1 + l2 - 1e-5)
    u = v / D
    w = K1 - H
    w = w - u * w.dot(u)
    w.normalize()
    ca = (l1 * l1 + Dc * Dc - l2 * l2) / (2.0 * l1 * Dc)
    sa = math.sqrt(max(0.0, 1.0 - ca * ca))
    K = H + l1 * (ca * u + sa * w)
    end = H + u * Dc
    qf = (K1 - H).rotation_difference(K - H)
    qt = (qf @ (E1 - K1)).rotation_difference(end - K)
    M[cn] = mat(C, rc @ rest_q[cn])
    M[fn] = mat(H, qf @ rc @ rest_q[fn])
    M[tn] = mat(K, qt @ qf @ rc @ rest_q[tn])
    return (end - target).length


def leg_targets(t):
    """Desired armature-space matrix of every tarsus at time t (feet rigid from there on)."""
    out = {}
    for p, s in LEGS:
        head0, toe0 = foot_rest[(p, s)]
        toe = toe0.copy()
        rw = Quaternion()
        if p == "front":
            l = (LIFT_L if s == "L" else LIFT_R)(t)
            if l > 0.0:
                hz = l * l * l             # horizontal offset only once the toe is clear of the ground
                toe += Vector(((LIFT_OUT if s == "L" else -LIFT_OUT) * hz, LIFT_BACK[s] * hz, LIFT_H[s] * l))
                rw = rx(LIFT_PITCH * l)
        head = toe - rw @ (toe0 - head0)
        out[(p, s)] = mat(head, rw @ rest_q["tarsus_%s.%s" % (p, s)])
    return out


def set_pose(t):
    th = math.radians(mix(ROOT_PITCH, t))
    m = (Matrix.Translation(Vector((0.0, mix(ROOT_Y, t), mix(ROOT_Z, t)))) @ Matrix.Translation(PIVOT)
         @ Matrix.Rotation(th, 4, "X") @ Matrix.Translation(-PIVOT) @ rest["thorax"])
    pb["thorax"].matrix_basis = rest["thorax"].inverted() @ m
    pb["prothorax"].rotation_quaternion = rx(mix(PRO, t, 0.2))
    pb["neck"].rotation_quaternion = rx(mix(NECK, t, 0.5))
    pb["head"].rotation_quaternion = rx(mix(HEAD, t, 0.9))
    for i in range(1, 5):
        lag = 0.6 + 0.45 * i
        pb["abdomen_%d" % i].rotation_quaternion = rx(mix(ABD, t, lag) + 7.0 * TAIL(t - 0.4 * i))
    for s in ("L", "R"):
        pb["mandible_1.%s" % s].rotation_quaternion = rx(30.0 * JAW(t))
        pb["mandible_2.%s" % s].rotation_quaternion = rx(12.0 * JAW(t - 0.3))
        for i in range(1, 7):
            gain = 4.0 + 0.8 * i
            pb["antenna_%d.%s" % (i, s)].rotation_quaternion = rx(gain * ANTN(t - 0.35 * i - (0.3 if s == "R" else 0.0)))
    return leg_targets(t)


# ---- sample every frame ------------------------------------------------------------------------------
samples = []           # per frame: {bone: (loc, quat)}
resid = {k: 0.0 for k in LEGS}
skip = set()
for p, s in LEGS:
    skip.add("foot_%s.%s" % (p, s))
    skip.add("toe_%s.%s" % (p, s))
for f in range(1, N + 1):
    t = float(f - 1)
    tg = set_pose(t)
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()
    pe = rig.evaluated_get(dg).pose.bones
    M = {n: pe[n].matrix.copy() for n in order}
    for (p, s), mt in tg.items():
        r = solve_leg(p, s, M, mt.to_translation())
        if r > 1e-4:
            print("CHK reach miss %s.%s t=%d %.4f" % (p, s, t, r))
        resid[(p, s)] = max(resid[(p, s)], r)
        M["tarsus_%s.%s" % (p, s)] = mt
    cur = {}
    for n in order:
        if n in skip:
            continue
        par = bones[n].parent
        if par is None:
            basis = rest[n].inverted() @ M[n]
        else:
            basis = (rest[par.name].inverted() @ rest[n]).inverted() @ M[par.name].inverted() @ M[n]
        loc, quat, _ = basis.decompose()
        if samples and samples[-1][n][1].dot(quat) < 0.0:
            quat.negate()
        cur[n] = (loc, quat)
    samples.append(cur)
samples.append(samples[0])     # frame 1+N == frame 1
print("leg reach residual max (m):", {"%s.%s" % k: round(v, 5) for k, v in resid.items()})

# ---- write plain keyframes ------------------------------------------------------------------------------
for b in pb:
    b.matrix_basis = Matrix.Identity(4)

old = bpy.data.actions.get(ACTION)
if old:
    bpy.data.actions.remove(old)
act = bpy.data.actions.new(ACTION)
act.use_fake_user = True
frames = list(range(1, N + 2))


def write_curve(bone, prop, idx, values):
    fc = act.fcurves.new('pose.bones["%s"].%s' % (bone, prop), index=idx, action_group=bone)
    fc.keyframe_points.add(len(frames))
    co = []
    for fr, v in zip(frames, values):
        co.extend((float(fr), v))
    fc.keyframe_points.foreach_set("co", co)
    for kp in fc.keyframe_points:
        kp.interpolation = "LINEAR"
    fc.update()


for n in order:
    if n in skip:
        continue
    locs = [smp[n][0] for smp in samples]
    quats = [smp[n][1] for smp in samples]
    if n == "thorax" or (n.startswith("tarsus") and max(l.length for l in locs) > 1e-6):
        for i in range(3):
            write_curve(n, "location", i, [l[i] for l in locs])
    for i in range(4):
        write_curve(n, "rotation_quaternion", i, [q[i] for q in quats])

act.use_frame_range = True
act.frame_start = 1
act.frame_end = 1 + N
act["speed_mps"] = 0.0
rig.animation_data_create()
rig.animation_data.action = act

# ---- self-check on the baked result --------------------------------------------------------------------
track = ["head", "mandible_2.L", "toe_front.L", "toe_front.R", "toe_mid.L", "toe_mid.R", "toe_back.L",
         "toe_back.R", "abdomen_4"]
import numpy as np
allp = {n: [] for n in order}
body = bpy.data.objects["body"]
V = []
for fr in frames:
    scene.frame_set(fr)
    dg = bpy.context.evaluated_depsgraph_get()
    pe = rig.evaluated_get(dg).pose.bones
    for n in order:
        allp[n].append(pe[n].tail.copy())
    ob = body.evaluated_get(dg)
    me = ob.to_mesh()
    co = np.empty(len(me.vertices) * 3, dtype=np.float32)
    me.vertices.foreach_get("co", co)
    V.append(co.reshape(-1, 3).astype(np.float64))
    ob.to_mesh_clear()
V = np.array(V[:-1])
acc = np.linalg.norm(np.roll(V, -1, 0) - 2 * V + np.roll(V, 1, 0), axis=2) * 100
A = np.percentile(acc, 99, axis=1)
print("CHK A99 (t=0..):", " ".join("%.1f" % a for a in A))
spd = np.linalg.norm(np.roll(V, -1, 0) - V, axis=2) * 100
print("CHK V99 (t=0..):", " ".join("%.1f" % a for a in np.percentile(spd, 99, axis=1)))
print("CHK Amax (t=0..):", " ".join("%.1f" % a for a in acc.max(axis=1)))
for n in track:
    p0 = allp[n][0]
    d = [(q - p0).length for q in allp[n]]
    k = max(range(len(d)), key=lambda i: d[i])
    print("CHK %-13s maxdist %.3f at f%d  minz %.3f  end-start %.5f" %
          (n, d[k], frames[k], min(q.z for q in allp[n]), d[-1]))
hd = allp["head"]
print("CHK head per-frame step (cm):", " ".join("%.0f" % (100 * (hd[i + 1] - hd[i]).length) for i in range(N)))
zz = []
for n in order:
    q = allp[n][:-1]
    L = len(q)
    for i in range(L):
        a = q[i] - q[i - 1]
        b = q[(i + 1) % L] - q[i]
        if a.dot(b) < 0.0:
            zz.append((min(a.length, b.length), "zig:" + n, frames[i]))
        sp = (q[i] - (q[i - 1] + q[(i + 1) % L]) * 0.5).length
        sn = ((q[i - 1] - (q[i - 2] + q[i]) * 0.5).length
              + (q[(i + 1) % L] - (q[i] + q[(i + 2) % L]) * 0.5).length) * 0.5
        zz.append((sp - sn, "spk:" + n, frames[i]))
zz.sort(reverse=True)
print("CHK top:", " ".join("%.1f/%s/f%d" % (100 * v, n, f) for v, n, f in zz[:16]))
scene.frame_set(1)
