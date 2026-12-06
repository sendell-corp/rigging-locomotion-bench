"""Gorilla run: lateral-sequence knuckle-run, baked FK/IK into pose-bone keyframes (Blender 4.2).

Poses are solved analytically (2-bone IK for the four limbs, FK for spine / head), then the planted
feet and knuckles are refined against the deformed mesh so that their lowest vertices rest on z = 0.
"""
import bpy
import math
import numpy as np
from mathutils import Vector, Matrix

# ---------------------------------------------------------------- parameters
N = 14                 # frames in the loop (frame 1 .. 1+N)
FPS = 24.0
S = 9                  # stance length in frames (p = 0..S is on the ground)
V = 2.2                # stride speed, m/s
E = V * S / FPS        # ground excursion of a planted limb in the body frame
SWING = N - S

# touch-down frame of each limb: lateral sequence LH, LF, RH, RF
TD = {'LH': 0.0, 'LF': N / 4, 'RH': N / 2, 'RF': 3 * N / 4}

BALL_Z = 0.075         # initial guess of ball height when planted (refined by mesh calibration)
FING_Z = 0.000         # initial guess of fingertip height when planted
ZT = 0.004             # target height of the lowest foot/hand vertex while planted
ZG = 0.002             # minimum allowed height of any vertex of the lower limb
FOOT_X = 0.34
HAND_X = 0.30
YC_H = {'LH': 0.38, 'RH': 0.32}   # centre of hind stance (ball y); the right hip sits 6 cm further forward
YC_F = -0.74           # centre of fore stance (fingertip y)
FOOT_H = 0.22          # swing clearance
HAND_H = 0.24

ROOT_DROP = 0.10
PITCH0 = 0.12          # spine nose-down

rig = bpy.data.objects['rig']
body = bpy.data.objects['body']
adata = rig.data
names = [pb.name for pb in rig.pose.bones]

REST = {n: adata.bones[n].matrix_local.copy() for n in names}
PAR = {n: (adata.bones[n].parent.name if adata.bones[n].parent else None) for n in names}
REL = {n: (REST[PAR[n]].inverted() @ REST[n]) if PAR[n] else REST[n].copy() for n in names}
LEN = {n: adata.bones[n].length for n in names}
HEAD0 = {n: REST[n].translation.copy() for n in names}
TAIL0 = {n: REST[n] @ Vector((0, LEN[n], 0)) for n in names}

POSE = {}
BASIS = {}
DOFF = {key: {} for key in TD}    # per-limb (dx, dy, dz) correction for each stance frame k (filled by calibration)
ADJ = [np.zeros(2) for _ in range(N)]   # root x/y offset per frame (keeps the centre of mass over the support)


def doff(key, k):
    return np.array(DOFF[key].get(k, (0.0, 0.0, 0.0)))


def rx(a):
    return Matrix.Rotation(a, 3, 'X')


def ry(a):
    return Matrix.Rotation(a, 3, 'Y')


def rz(a):
    return Matrix.Rotation(a, 3, 'Z')


def head_of(n):
    if PAR[n] is None:
        return REST[n].translation.copy()
    return (POSE[PAR[n]] @ REL[n]).translation.copy()


def parent_delta(n):
    p = PAR[n]
    if p is None:
        return Matrix.Identity(3)
    return POSE[p].to_3x3() @ REST[p].to_3x3().inverted()


def commit(n, M):
    p = PAR[n]
    if p:
        B = REL[n].inverted() @ POSE[p].inverted() @ M
    else:
        B = REST[n].inverted() @ M
    POSE[n] = M
    BASIS[n] = (B.to_quaternion(), B.to_translation())


def place(n, R=None):
    """Rotate the bone about its head by R (armature axes) on top of the parent's deviation."""
    Rm = (R if R is not None else Matrix.Identity(3)) @ parent_delta(n) @ REST[n].to_3x3()
    commit(n, Matrix.Translation(head_of(n)) @ Rm.to_4x4())


def place_abs(n, R):
    """Absolute orientation: R (armature axes) applied to the rest orientation."""
    Rm = R @ REST[n].to_3x3()
    commit(n, Matrix.Translation(head_of(n)) @ Rm.to_4x4())


def place_dir(n, d):
    Rref = parent_delta(n) @ REST[n].to_3x3()
    yref = Rref @ Vector((0, 1, 0))
    q = yref.rotation_difference(d.normalized())
    Rm = q.to_matrix() @ Rref
    commit(n, Matrix.Translation(head_of(n)) @ Rm.to_4x4())


def ik2(up, lo, T, pole):
    A = head_of(up)
    l1, l2 = LEN[up], LEN[lo]
    v = T - A
    stretch = v.length / (l1 + l2)
    d = min(max(v.length, abs(l1 - l2) + 1e-3), (l1 + l2) * 0.9995)
    u = v.normalized()
    a = (l1 * l1 - l2 * l2 + d * d) / (2 * d)
    h = math.sqrt(max(l1 * l1 - a * a, 0.0))
    nrm = pole - u * pole.dot(u)
    nrm.normalize()
    Ep = A + u * a + nrm * h
    place_dir(up, Ep - A)
    place_dir(lo, T - Ep)
    return stretch


def smooth(a, b, x):
    t = min(max((x - a) / (b - a), 0.0), 1.0)
    return t * t * (3 - 2 * t)


def stance_frames(key):
    ks = [k for k in range(N) if (k - TD[key]) % N <= S]
    return sorted(ks, key=lambda k: (k - TD[key]) % N)


def limb_path(key, k, y_front):
    """Planted limb: ground point moves backward (+y) at V (so it is fixed in the world).
    Swing: hermite arc forward. Returns (y, z_offset, lift, p, s, in_swing)."""
    p = (k - TD[key]) % N
    if p <= S:
        return y_front + E * p / S, Vector(doff(key, k)), 0.0, p, 0.0, False
    s = (p - S) / SWING
    # the limb travels one stride D through the world with zero world-speed at lift-off and touch-down
    # (so in the body frame it leaves and lands at exactly the ground speed V, without overshoot)
    D = V * N / FPS
    g = s * s * (3 - 2 * s)
    y = y_front + E - D * g + V * (SWING / FPS) * s
    lift = 0.5 - 0.5 * math.cos(2 * math.pi * s ** 0.85)
    ks = stance_frames(key)
    ss = smooth(0.0, 1.0, s)
    dz = Vector(doff(key, ks[-1]) * (1 - ss) + doff(key, ks[0]) * ss)
    return y, dz, lift, p, s, True


# ---------------------------------------------------------------- per-frame solve
def solve(k):
    POSE.clear()
    BASIS.clear()
    ph = 2 * math.pi * k / N
    bob = math.cos(4 * math.pi * (k - 5.0) / N)         # +1 at compression
    sway = 0.02 * math.cos(2 * math.pi * (k - 5.0) / N)
    psi_p = -0.07 * math.cos(ph)                         # pelvis yaw
    psi_s = -0.06 * math.cos(2 * math.pi * (k - N / 4) / N)   # shoulder yaw
    roll_p = 0.025 * math.cos(2 * math.pi * (k - 12.0) / N)

    # --- root (pelvis)
    pivot = Vector((0.0, 0.5, 1.1))
    off = Vector((sway + ADJ[k][0], ADJ[k][1], -ROOT_DROP - 0.004 * bob))
    Rr = ry(roll_p) @ rz(psi_p)
    M = Matrix.Translation(pivot + off) @ Rr.to_4x4() @ Matrix.Translation(-pivot) @ REST['root']
    commit('root', M)

    # --- spine
    pitch = PITCH0 + 0.006 * bob
    twist = psi_s - psi_p
    for sn in ('spine_1', 'spine_2', 'spine_3', 'spine_4'):
        place(sn, rz(twist / 4) @ rx(pitch / 4) @ ry(-roll_p / 4))

    # --- neck / head (partly stabilised in the world)
    place_abs('neck', rz(-0.3 * psi_s) @ rx(-0.03))
    place_abs('head', rz(-0.5 * psi_s) @ rx(-0.09))

    # --- arms
    stats = []
    for key, side, c in (('RF', -1, 'R'), ('LF', 1, 'L')):
        pc = (k - TD[key]) % N
        clav = 'clavicle.' + c
        up, fo, ha, fi = 'upper_arm.' + c, 'forearm.' + c, 'hand.' + c, 'fingers.' + c
        place(clav, rz(-side * 0.07 * math.cos(2 * math.pi * pc / N)))
        y, dz, lift, p, s, sw = limb_path(key, k, YC_F - E / 2)
        if not sw:
            phi = 0.05 + 0.20 * smooth(S - 4, S, p)
            curl = 0.0
        else:
            phi = 0.05 + 0.20 * (1 - smooth(0.0, 0.9, s)) + 0.30 * math.sin(math.pi * s) ** 2
            curl = 0.7 * math.sin(math.pi * s) ** 4
        Fp = Vector((side * HAND_X, y, FING_Z + HAND_H * lift)) + dz
        wrist = Fp + rx(phi) @ (HEAD0[ha] - TAIL0[fi])
        st = ik2(up, fo, wrist, Vector((side * 0.5, 1.0, 0.2)))
        stats.append((key, p, st))
        place_abs(ha, rx(phi))
        place_abs(fi, rx(phi + curl))

    # --- legs
    for key, side, c in (('LH', 1, 'L'), ('RH', -1, 'R')):
        th, sh, ft, to = 'thigh.' + c, 'shin.' + c, 'foot.' + c, 'toe.' + c
        y, dz, lift, p, s, sw = limb_path(key, k, YC_H[key] - E / 2)
        if not sw:
            phi = 0.10 + 0.25 * smooth(S - 4, S, p) + 0.18 * (1 - smooth(0.0, 4.0, p))
            theta = 0.0
        else:
            phi = 0.10 + 0.25 * (1 - smooth(0.0, 0.5, s)) + 0.18 * smooth(0.5, 1.0, s)
            theta = 0.30 * math.sin(math.pi * s) ** 4
        Bp = Vector((side * FOOT_X, y, BALL_Z + FOOT_H * lift)) + dz
        ankle = Bp + rx(phi) @ (HEAD0[ft] - TAIL0[ft])
        st = ik2(th, sh, ankle, Vector((side * 0.2, -1.0, 0.0)))
        stats.append((key, p, st))
        place_abs(ft, rx(phi))
        place_abs(to, rx(theta))
    return stats


# ---------------------------------------------------------------- mesh feedback
vg_names = {g.index: g.name for g in body.vertex_groups}
dom = []
for v in body.data.vertices:
    dom.append(vg_names[max(v.groups, key=lambda x: x.weight).group] if v.groups else '')
dom = np.array(dom)
NARROW = {
    'LH': ('foot.L', 'toe.L'), 'RH': ('foot.R', 'toe.R'),
    'LF': ('hand.L', 'fingers.L'), 'RF': ('hand.R', 'fingers.R'),
}
BROAD = {
    'LH': ('shin.L', 'foot.L', 'toe.L'), 'RH': ('shin.R', 'foot.R', 'toe.R'),
    'LF': ('forearm.L', 'hand.L', 'fingers.L'), 'RF': ('forearm.R', 'hand.R', 'fingers.R'),
}
M_NARROW = {key: np.isin(dom, gs) for key, gs in NARROW.items()}
M_BROAD = {key: np.isin(dom, gs) for key, gs in BROAD.items()}
MW = np.array(body.matrix_world)


def eval_mesh():
    """Pose the rig with the current BASIS and return deformed vertex positions (world)."""
    for n in names:
        pb = rig.pose.bones[n]
        q, loc = BASIS[n]
        pb.rotation_quaternion = q
        if n == 'root':
            pb.location = loc
    bpy.context.view_layer.update()
    eb = body.evaluated_get(bpy.context.evaluated_depsgraph_get())
    me = eb.to_mesh()
    co = np.empty(len(me.vertices) * 3, dtype=np.float64)
    me.vertices.foreach_get('co', co)
    eb.to_mesh_clear()
    co = co.reshape(-1, 3)
    return co @ MW[:3, :3].T + MW[:3, 3]


def hull(points):
    pts = sorted(set(map(tuple, np.round(points, 4))))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def inside(poly, pt):
    if len(poly) < 3:
        return False
    sgn = []
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        sgn.append((b[0] - a[0]) * (pt[1] - a[1]) - (b[1] - a[1]) * (pt[0] - a[0]))
    return all(x >= 0 for x in sgn) or all(x <= 0 for x in sgn)


# ---------------------------------------------------------------- calibrate planted limbs on the mesh
def unwrap_times(ks):
    return [(k if k >= ks[0] else k + N) / FPS for k in ks]


def support_shift(co):
    """Shift (x, y) that brings the mesh centroid inside the (shrunk) support polygon, or None."""
    gp = co[co[:, 2] < 0.02][:, :2]
    if len(gp) < 3:
        return None
    poly = hull(gp)
    if len(poly) < 3:
        return None
    c = np.mean(poly, axis=0)
    shrunk = [tuple(c + 0.7 * (np.array(v) - c)) for v in poly]
    cm = co.mean(axis=0)[:2]
    if inside(shrunk, cm):
        return None
    for a in np.linspace(0.1, 1.0, 10):
        pt = cm + a * (c - cm)
        if inside(shrunk, pt):
            return pt - cm
    return c - cm


try:
    for it in range(6):
        cos = []
        for k in range(N):
            solve(k)
            cos.append(eval_mesh())
        for key in TD:
            ks = stance_frames(key)
            ts = unwrap_times(ks)
            # height: lowest vertex of the foot/hand on z = ZT, nothing of the lower limb below ZG
            for k in ks:
                co = cos[k]
                zn = co[M_NARROW[key], 2].min()
                zb = co[M_BROAD[key], 2].min()
                DOFF[key].setdefault(k, [0.0, 0.0, 0.0])
                DOFF[key][k][2] += 0.9 * max(ZT - zn, ZG - zb)
            # no horizontal creep: keep the ground-contact vertices still in the world
            cum = np.zeros(2)
            for i in range(1, len(ks)):
                ca, cb = cos[ks[i - 1]], cos[ks[i]]
                com = M_BROAD[key] & (ca[:, 2] < 0.02) & (cb[:, 2] < 0.02)
                if com.sum() == 0:
                    continue
                d = (cb[com, :2] - np.array([0.0, V * ts[i]])) - (ca[com, :2] - np.array([0.0, V * ts[i - 1]]))
                cum += d.mean(axis=0)
                DOFF[key][ks[i]][0] -= 0.8 * cum[0]
                DOFF[key][ks[i]][1] -= 0.8 * cum[1]
    # light smoothing of the vertical corrections along each stance
    for key in TD:
        ks = stance_frames(key)
        z = [DOFF[key][k][2] for k in ks]
        for i in range(1, len(ks) - 1):
            DOFF[key][ks[i]][2] = 0.25 * z[i - 1] + 0.5 * z[i] + 0.25 * z[i + 1]
except Exception as exc:       # never let the feedback break the animation
    import traceback
    traceback.print_exc()
    print('DBG calibration failed:', exc)
    DOFF = {key: {} for key in TD}
    ADJ = [np.zeros(2) for _ in range(N)]

# ---------------------------------------------------------------- bake
data = []
worst = {}
diag = []
cos_k = []
roots = []
for k in range(N):
    st = solve(k)
    for key, p, r in st:
        worst[key] = max(worst.get(key, 0.0), r)
    data.append({n: (BASIS[n][0].copy(), BASIS[n][1].copy()) for n in names})
    roots.append(np.array(POSE['root'].translation))
    try:
        co = eval_mesh()
        cos_k.append(co)
        zl = {key: float(co[M_NARROW[key], 2].min()) for key in TD}
        gp = co[co[:, 2] < 0.02][:, :2]
        poly = hull(gp) if len(gp) >= 3 else []
        cm = co.mean(axis=0)
        iz = int(np.argmin(co[:, 2]))
        diag.append((k, float(co[iz, 2]), dom[iz], zl, (float(cm[0]), float(cm[1]), float(cm[2])), inside(poly, (cm[0], cm[1]))))
    except Exception as exc:
        print('DBG diag failed', exc)
print('DBG max stretch ratio per limb:', {a: round(b, 3) for a, b in worst.items()})
for k, zall, gname, zl, cm, ins in diag:
    print('DBG k%02d min z %+.3f (%s) limbs %s cm (%.3f %.3f %.3f) in %s' % (
        k, zall, gname, {a: round(b, 3) for a, b in zl.items()}, cm[0], cm[1], cm[2], ins))
print('DBG in-support frames: %d / %d' % (sum(1 for d in diag if d[5]), len(diag)))
if len(diag) == N:
    cm_arr = np.array([d[4] for d in diag])
    for ax, nm in enumerate('xyz'):
        a = cm_arr[:, ax]
        print('DBG cm 2nd diff (cm)', nm, [round(float((a[i - 1] - 2 * a[i] + a[(i + 1) % N]) * 100), 2) for i in range(N)])
    # candidate "pop" signals: second difference (cm) of the vertex cloud / root, per frame
    A = np.array([cos_k[i - 1] - 2 * cos_k[i] + cos_k[(i + 1) % N] for i in range(N)]) * 100
    mag = np.linalg.norm(A, axis=2)
    print('DBG vert accel median', [round(float(np.median(mag[i])), 2) for i in range(N)])
    print('DBG vert accel p75   ', [round(float(np.percentile(mag[i], 75)), 2) for i in range(N)])
    print('DBG vert accel p90   ', [round(float(np.percentile(mag[i], 90)), 2) for i in range(N)])
    print('DBG vert accel mean  ', [round(float(mag[i].mean()), 2) for i in range(N)])
    rt = np.array(roots)
    print('DBG root accel', [round(float(np.linalg.norm((rt[i - 1] - 2 * rt[i] + rt[(i + 1) % N]) * 100)), 2) for i in range(N)])
    gmask = np.array([(c[:, 2] < 0.02) for c in cos_k])
    gm = [float(np.linalg.norm(A[i][gmask[i]], axis=1).max()) if gmask[i].any() else 0.0 for i in range(N)]
    print('DBG ground-vertex max accel', [round(g, 2) for g in gm])
    # replicate "sliding": horizontal travel (world) of limb vertices that stay < 2 cm in consecutive stance frames
    for key in TD:
        ks = stance_frames(key)
        rows = []
        for a, b in zip(ks[:-1], ks[1:]):
            ca, cb = cos_k[a], cos_k[b]
            ta = a / FPS
            tb = (b if b > a else b + N) / FPS
            for m_, tag in ((M_NARROW[key], 'n'), (M_BROAD[key], 'b')):
                com = m_ & (ca[:, 2] < 0.02) & (cb[:, 2] < 0.02)
                if com.sum() == 0:
                    rows.append((tag, 0, 0.0, 0.0))
                    continue
                dxy = (cb[com, :2] - np.array([0, V * tb])) - (ca[com, :2] - np.array([0, V * ta]))
                dd = np.linalg.norm(dxy, axis=1)
                rows.append((tag, int(com.sum()), float(dd.mean()) * 100, float(dd.max()) * 100))
        for tag in ('n', 'b'):
            rr = [r for r in rows if r[0] == tag]
            print('DBG slide %s %s: sum-of-mean %.2f cm, sum-of-max %.2f cm  pairs %s' % (
                key, tag, sum(r[2] for r in rr), sum(r[3] for r in rr), [round(r[2], 1) for r in rr]))

# quaternion sign continuity
for n in names:
    for i in range(1, N):
        if data[i][n][0].dot(data[i - 1][n][0]) < 0:
            data[i][n] = (-data[i][n][0], data[i][n][1])
    if data[N - 1][n][0].dot(data[0][n][0]) < 0:
        print('DBG wrap sign flip risk', n)
data.append(data[0])   # frame 1+N == frame 1

# clean pose, then build the action
for pb in rig.pose.bones:
    pb.rotation_quaternion = (1, 0, 0, 0)
    pb.location = (0, 0, 0)
if rig.animation_data is None:
    rig.animation_data_create()
for a in list(bpy.data.actions):
    if a.name == 'run':
        bpy.data.actions.remove(a)
act = bpy.data.actions.new('run')
rig.animation_data.action = act

for n in names:
    pb = rig.pose.bones[n]
    pb.rotation_mode = 'QUATERNION'
    chans = [('rotation_quaternion', i, lambda d, i=i: d[n][0][i]) for i in range(4)]
    if n == 'root':
        chans += [('location', i, lambda d, i=i: d[n][1][i]) for i in range(3)]
    for dp, idx, getter in chans:
        fc = act.fcurves.new(f'pose.bones["{n}"].{dp}', index=idx, action_group=n)
        fc.keyframe_points.add(len(data))
        for j, d in enumerate(data):
            kp = fc.keyframe_points[j]
            kp.co = (1 + j, getter(d))
            kp.interpolation = 'LINEAR'
        fc.update()

act.use_frame_range = True
act.frame_start = 1
act.frame_end = 1 + N
act.use_cyclic = False
act['speed_mps'] = V
bpy.context.scene.frame_start = 1
bpy.context.scene.frame_end = N
bpy.context.scene.frame_set(1)
