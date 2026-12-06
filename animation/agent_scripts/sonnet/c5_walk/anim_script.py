"""Knuckle-walk cycle for the gorilla rig: action 'walk', 24 fps, in place.

Own FK + analytic two-bone IK in armature space, plus a small mesh-aware
foot-lock solve (the skinned sole vertices that touch the ground are kept still
in world space during stance); the result is baked into pose-bone
quaternion/location keyframes (no constraints, drivers or helpers).
Diagonal-sequence gait: LH, RF, RH, LF at quarter-cycle offsets, duty 21/28.
"""
import math
import numpy as np
import bpy
from mathutils import Matrix, Vector

# ---------------------------------------------------------------- parameters
OV = globals().get('OV', {})   # parameter overrides (only used by my offline sweeps)
N = 28                       # frames per cycle (frame_end = 1 + N)
FPS = 24
NSW = OV.get('NSW', 7)       # swing frames per limb
DUTY = (N - NSW) / N         # fraction of the cycle each limb is on the ground
STRIDE = OV.get('STRIDE', 0.74)   # metres travelled per cycle
SPEED = STRIDE * FPS / N     # m/s, declared in action["speed_mps"]
L_ST = STRIDE * DUTY         # contact travel relative to the body in stance

ROOT_DROP = OV.get('ROOT_DROP', 0.12)   # crouch of the pelvis relative to rest
BOB = 0.010                  # vertical bob, twice per cycle
SWAY = OV.get('SWAY', 0.16)   # lateral body shift towards the support side
PELVIS_YAW = 0.06            # rad
SHOULDER_YAW = 0.07          # rad
AP_LEG = OV.get('AP_LEG', 0.09)     # constant heel-up pitch of the hind feet in stance (rad)
AP_ARM = OV.get('AP_ARM', 0.06)
AX_LEG = OV.get('AX_LEG', 0.25)     # extra toe-down pitch of the hind feet at mid swing (rad)
GROUND_TOL = 0.02            # harness: vertices below 2 cm count as on the ground

rig = bpy.data.objects['rig']
body = bpy.data.objects['body']
bones = rig.data.bones

# ------------------------------------------------------------ rest-pose data
order = []


def _collect(b):
    order.append(b.name)
    for c in b.children:
        _collect(c)


for b in bones:
    if b.parent is None:
        _collect(b)

rest = {b.name: b.matrix_local.copy() for b in bones}
rest_inv = {n: rest[n].inverted() for n in order}
par = {b.name: (b.parent.name if b.parent else None) for b in bones}
lrest = {n: (rest[par[n]].inverted() @ rest[n]) if par[n] else rest[n].copy() for n in order}
Rrest = {n: rest[n].to_quaternion().to_matrix() for n in order}


def head(n):
    return rest[n].translation.copy()


def tail(n):
    return Vector(bones[n].tail_local)


def Rx(a):
    return Matrix.Rotation(a, 3, 'X')


def Ry(a):
    return Matrix.Rotation(a, 3, 'Y')


def Rz(a):
    return Matrix.Rotation(a, 3, 'Z')


# ------------------------------------------------------------- pose solver
M = {}   # armature-space pose matrices of the current frame
B = {}   # basis (local) matrices of the current frame


def base(n):
    p = par[n]
    return (M[p] @ lrest[n]) if p else rest[n]


def set_delta(n, Rd):
    """World-axis rotation Rd about the bone's own head, on top of the inherited pose."""
    b = base(n)
    R = b.to_quaternion().to_matrix()
    Rb = R.inverted() @ Rd @ R
    B[n] = Rb.to_4x4()
    M[n] = b @ B[n]


def set_abs(n, Rabs):
    b = base(n)
    Rb = b.to_quaternion().to_matrix().inverted() @ Rabs
    B[n] = Rb.to_4x4()
    M[n] = b @ B[n]


def set_root(d, Rd):
    h = head('root')
    G = Matrix.Translation(h + d) @ Rd.to_4x4() @ Matrix.Translation(-h)
    Bm = rest['root'].inverted() @ G @ rest['root']
    B['root'] = Bm
    M['root'] = rest['root'] @ Bm


def aim(n, target_dir):
    """Rotate bone n (minimal arc) so its Y axis points along target_dir."""
    b = base(n)
    cur = b.to_quaternion().to_matrix() @ Vector((0, 1, 0))
    q = cur.rotation_difference(target_dir.normalized())
    set_delta(n, q.to_matrix())


def ik_two_bone(up, lo, e1, A, pole):
    H = base(up).translation
    l1 = (head(lo) - head(up)).length
    l2 = (head(e1) - head(lo)).length
    d = A - H
    dist = d.length
    dist_c = min(max(dist, abs(l1 - l2) + 1e-4), l1 + l2 - 1e-4)
    u = d.normalized()
    a = (l1 * l1 - l2 * l2 + dist_c * dist_c) / (2 * dist_c)
    h = math.sqrt(max(l1 * l1 - a * a, 0.0))
    pp = pole - u * pole.dot(u)
    pp.normalize()
    K = H + u * a + pp * h
    aim(up, K - H)
    K2 = base(lo).translation
    aim(lo, A - K2)
    return dist - dist_c      # > 0 when the target was out of reach


# ------------------------------------------------------- skinned zone data
def build_zone(sel):
    """Vertices selected by sel(co) -> arrays for a fast linear-blend-skinning evaluation."""
    names = {g.index: g.name for g in body.vertex_groups}
    idx, co, wl = [], [], []
    for v in body.data.vertices:
        if sel(v.co):
            idx.append(v.index)
            co.append(body.matrix_world @ v.co)
            wl.append([(names[g.group], g.weight) for g in v.groups if g.weight > 1e-6 and names[g.group] in rest])
    bl = sorted({b for w in wl for b, _ in w})
    W = np.zeros((len(idx), len(bl)))
    for i, w in enumerate(wl):
        for b, x in w:
            W[i, bl.index(b)] += x
    s = W.sum(axis=1, keepdims=True)
    s[s < 1e-9] = 1.0
    W = W / s
    V0 = np.array([[c.x, c.y, c.z, 1.0] for c in co])
    return {'idx': idx, 'bones': bl, 'W': W, 'V0': V0}


def skin(z):
    out = np.zeros((len(z['idx']), 3))
    for j, b in enumerate(z['bones']):
        S = np.array((M[b] if b in M else rest[b]) @ rest_inv[b])
        out += z['W'][:, j:j + 1] * (z['V0'] @ S.T)[:, :3]
    return out


ZONE_SEL = {
    'HL': lambda c: c.z < 0.15 and c.y > -0.4 and c.x > 0,
    'HR': lambda c: c.z < 0.15 and c.y > -0.4 and c.x < 0,
    'FL': lambda c: c.z < 0.15 and c.y <= -0.4 and c.x > 0,
    'FR': lambda c: c.z < 0.15 and c.y <= -0.4 and c.x < 0,
}


# ----------------------------------------------------------------- limbs
def smoothstep_ramp(s, s0):
    if s <= s0:
        return 0.0
    x = (s - s0) / (1.0 - s0)
    return x * x * (3 - 2 * x)


class Limb:
    def __init__(self, key, up, lo, e1, e2, phase, cx, cy_neutral, lift, amp1, amp2_swing,
                 pole, clav=None, clav_k=0.0, ax=0.0):
        self.key = key
        self.up, self.lo, self.e1, self.e2 = up, lo, e1, e2
        self.phase, self.cx, self.cy = phase, cx, cy_neutral
        self.lift, self.amp1, self.amp2 = lift, amp1, amp2_swing
        self.ax = ax
        self.pole = Vector(pole).normalized()
        self.clav, self.clav_k = clav, clav_k
        self.zone = build_zone(ZONE_SEL[key])
        # put the lowest skinned vertex of the rest pose at ~1.5 mm above the ground
        self.rest_minz = float(self.zone['V0'][:, 2].min())
        self.z0 = max(tail(e2).z, 0.0) - (self.rest_minz - 0.0015)
        self.dE1 = tail(e1) - head(e1)
        self.dE2 = tail(e2) - tail(e1)
        self.y_front = cy_neutral - L_ST / 2.0
        self.y_back = cy_neutral + L_ST / 2.0
        self.delta = {}          # frame index -> 7 foot-lock corrections

    def track(self, t):
        """Contact point C (tail of e2) and the pitches of e1 / e2 at cycle time t."""
        phi = (t - self.phase) % 1.0
        if phi < DUTY:
            s = phi / DUTY
            y = self.y_front + L_ST * s
            z = self.z0
            a1 = self.amp1
            a2 = 0.0
        else:
            # swing: the foot barely moves in world space while it is still low, travels
            # forward while high, and lands with a ground-speed-matched touchdown
            u = (phi - DUTY) / (1.0 - DUTY)
            x = min(max((u - 0.05) / 0.9, 0.0), 1.0)
            g = x ** 3 * (x * (6 * x - 15) + 10)
            travel = (self.y_front - self.y_back) - STRIDE * (1.0 - DUTY)
            y = self.y_back + travel * g + STRIDE * (phi - DUTY)
            z = self.z0 + self.lift * math.sin(math.pi * u) ** 2
            a1 = self.amp1 + self.ax * math.sin(math.pi * u) ** 2
            a2 = self.amp2 * math.sin(math.pi * u)
        return Vector((self.cx, y, z)), a1, a2

    def solve(self, t, p=None):
        C, a1, a2 = self.track(t)
        if self.clav:
            rel = (C.y - self.cy) / (L_ST / 2.0)
            set_delta(self.clav, Rx(self.clav_k * rel))
        Bp = C - Rx(a2) @ self.dE2
        A = Bp - Rx(a1) @ self.dE1
        Rd = Matrix.Identity(3)
        dtoe = 0.0
        if p is not None:
            A = A + Vector((p[0], p[1], p[2]))
            Rd = Rz(p[5]) @ Ry(p[4]) @ Rx(p[3])
            dtoe = p[6]
        err = ik_two_bone(self.up, self.lo, self.e1, A, self.pole)
        set_abs(self.e1, Rd @ Rx(a1) @ Rrest[self.e1])
        set_abs(self.e2, Rd @ Rx(a2 + dtoe) @ Rrest[self.e2])
        return err


def make_limbs():
    limbs = {}
    for side, sx in (('L', 1.0), ('R', -1.0)):
        up, lo, e1, e2 = 'thigh.' + side, 'shin.' + side, 'foot.' + side, 'toe.' + side
        cy = head(up).y + 0.03 + (tail(e2).y - head(e1).y)
        limbs['H' + side] = Limb('H' + side, up, lo, e1, e2,
                                 phase=0.0 if side == 'L' else 0.5,
                                 cx=sx * 0.34, cy_neutral=cy,
                                 lift=0.13, amp1=AP_LEG, amp2_swing=-0.2,
                                 pole=(0.3 * sx, -1.0, 0.0), ax=AX_LEG)
    for side, sx in (('L', 1.0), ('R', -1.0)):
        cl, up, lo, e1, e2 = ('clavicle.' + side, 'upper_arm.' + side, 'forearm.' + side,
                              'hand.' + side, 'fingers.' + side)
        cy = head(up).y - 0.15 + (tail(e2).y - head(e1).y)
        limbs['F' + side] = Limb('F' + side, up, lo, e1, e2,
                                 phase=0.75 if side == 'L' else 0.25,
                                 cx=sx * 0.29, cy_neutral=cy,
                                 lift=0.11, amp1=AP_ARM, amp2_swing=0.5,
                                 pole=(0.4 * sx, 1.0, 0.0),
                                 clav=cl, clav_k=0.10)
    return limbs


LIMBS = make_limbs()
SPINE = ['spine_1', 'spine_2', 'spine_3', 'spine_4']


def pose_body(t):
    M.clear()
    B.clear()
    w = 2 * math.pi * t
    dz = -ROOT_DROP - BOB * math.cos(4 * w)
    dx = SWAY * math.sin(w)
    yaw_pelvis = -PELVIS_YAW * math.cos(w)
    set_root(Vector((dx, 0.0, dz)), Rz(yaw_pelvis))
    yaw_sh = SHOULDER_YAW * math.sin(w)
    per = (yaw_sh - yaw_pelvis) / len(SPINE)
    for n in SPINE:
        set_delta(n, Rz(per))
    set_delta('neck', Rz(-0.3 * yaw_sh))
    set_delta('head', Rz(-0.3 * yaw_sh))


def pose_frame(k):
    t = (k % N) / N
    pose_body(t)
    errs = {}
    for key in ('FL', 'FR', 'HL', 'HR'):
        L = LIMBS[key]
        errs[key] = L.solve(t, L.delta.get(k % N))
    return errs


# ---------------------------------------------- mesh-aware foot lock (stance)
REG = np.array([0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.15])


def lock_limb(L):
    """Per-frame small foot/hand corrections so that the skinned vertices touching
    the ground stay put in world space (frame-to-frame), like the harness measures."""
    n_st = int(round(DUTY * N))
    k0 = int(round(L.phase * N))
    zero = np.zeros(7)
    last = zero
    prevV = None
    step = np.array([0.0, SPEED / FPS, 0.0])
    for j in range(N):
        k = (k0 + j) % N
        t = k / N
        pose_body(t)
        if j >= n_st:
            p = last * (0.5 * (1.0 + math.cos(math.pi * (j - n_st + 1) / (N - n_st))))
            L.solve(t, p)
            V = skin(L.zone)
        else:
            P = np.zeros(len(L.zone['idx']), bool)
            tgt = None
            if prevV is not None:
                P = prevV[:, 2] < GROUND_TOL
                tgt = prevV + step

            def resid(q):
                pose_body(t)
                L.solve(t, q)
                V = skin(L.zone)
                r = []
                if P.any():
                    r.append((V[P] - tgt[P]).ravel())
                r.append(np.minimum(V[:, 2], 0.0) * 4.0)
                r.append(REG * q)
                return np.concatenate(r), V

            p = last.copy() if (j > 0) else zero.copy()
            r, V = resid(p)
            cost = float(r @ r)
            lam = 1e-3
            for _ in range(10):
                J = np.zeros((len(r), 7))
                for i in range(7):
                    q = p.copy()
                    q[i] += 1e-4
                    J[:, i] = (resid(q)[0] - r) / 1e-4
                H = J.T @ J
                g = J.T @ r
                improved = False
                for _try in range(4):
                    dp = -np.linalg.solve(H + lam * np.diag(np.diag(H) + 1e-6), g)
                    q = p + dp
                    r2, V2 = resid(q)
                    c2 = float(r2 @ r2)
                    if c2 < cost:
                        p, r, V, cost = q, r2, V2, c2
                        lam = max(lam * 0.3, 1e-7)
                        improved = True
                        break
                    lam *= 10
                if not improved:
                    break
            last = p
            pose_body(t)
            L.solve(t, p)
            V = skin(L.zone)
        L.delta[k] = p
        prevV = V


def slide_estimate(Vs):
    """Replica of the harness metric: sum over frames of the mean horizontal displacement
    of the vertices that are on the ground in two consecutive frames."""
    tot = 0.0
    step = SPEED / FPS
    per = []
    for f in range(len(Vs) - 1):
        a, b = Vs[f], Vs[f + 1]
        on = (a[:, 2] < GROUND_TOL) & (b[:, 2] < GROUND_TOL)
        if on.any():
            d = np.hypot(b[on, 0] - a[on, 0], b[on, 1] - a[on, 1] - step)
            tot += float(d.mean())
            per.append("%d:%.1f" % (f, float(d.mean()) * 100))
    if OV.get('VERBOSE'):
        print("DBG slide_per_frame", " ".join(per))
    return tot * 100.0


ALLV = None


def hull(pts):
    pts = sorted(set(map(tuple, np.round(pts, 5))))
    if len(pts) < 3:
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


def com_margin(V):
    """Signed margin (m) of the vertex centroid inside the convex hull of vertices < 2 cm (harness-like)."""
    com = V.mean(axis=0)[:2]
    h = hull(V[V[:, 2] < GROUND_TOL][:, :2])
    if len(h) < 3:
        return -1.0
    m = 9.0
    for i in range(len(h)):
        a, b = h[i], h[(i + 1) % len(h)]
        e = (b[0] - a[0], b[1] - a[1])
        ln = math.hypot(*e) or 1.0
        m = min(m, (e[0] * (com[1] - a[1]) - e[1] * (com[0] - a[0])) / ln)
    return m


# ------------------------------------------------------------- bake to action
def build():
    for key in ('HL', 'HR', 'FL', 'FR'):
        lock_limb(LIMBS[key])

    act = bpy.data.actions.new('walk')
    rig.animation_data_create()
    rig.animation_data.action = act
    for pb in rig.pose.bones:
        pb.rotation_mode = 'QUATERNION'

    fcs = {}
    for n in order:
        for i in range(4):
            fcs[(n, 'q', i)] = act.fcurves.new(f'pose.bones["{n}"].rotation_quaternion', index=i, action_group=n)
    for i in range(3):
        fcs[('root', 'l', i)] = act.fcurves.new('pose.bones["root"].location', index=i, action_group='root')

    prev = {}
    frames_M = {}
    Vs = {key: [] for key in LIMBS}
    margins = []
    global ALLV
    ALLV = build_zone(lambda c: True)
    worst_err = 0.0
    minz = 9.0
    for k in range(N + 1):
        f = 1 + k
        errs = pose_frame(k)
        worst_err = max(worst_err, max(abs(e) for e in errs.values()))
        bad = {key: round(e, 3) for key, e in errs.items() if abs(e) > 1e-3}
        if bad:
            print("DBG reach frame", f, bad)
        frames_M[f] = {n: M[n].copy() for n in order}
        for key in LIMBS:
            Vs[key].append(skin(LIMBS[key].zone))
        if k < N:
            margins.append(com_margin(skin(ALLV)))
        for n in order:
            q = B[n].to_quaternion()
            if n in prev:
                q.make_compatible(prev[n])
            prev[n] = q.copy()
            for i in range(4):
                fcs[(n, 'q', i)].keyframe_points.insert(f, q[i], options={'FAST'})
        loc = B['root'].to_translation()
        for i in range(3):
            fcs[('root', 'l', i)].keyframe_points.insert(f, loc[i], options={'FAST'})
        for n in order:
            minz = min(minz, M[n].translation.z, (M[n] @ Vector((0, bones[n].length, 0))).z)
    for fc in act.fcurves:
        fc.update()
    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    act["speed_mps"] = SPEED
    sc = bpy.context.scene
    sc.render.fps = FPS
    sc.frame_start = 1
    sc.frame_end = N
    print("DBG speed_mps=%.3f worst_reach_overshoot=%.4f min_bone_z=%.4f" % (SPEED, worst_err, minz))
    print("DBG slide_estimate_cm", {key: round(slide_estimate(Vs[key]), 2) for key in LIMBS})
    print("DBG com_inside_pct=%.0f min_margin_cm=%.1f" % (100.0 * sum(1 for m in margins if m > 0) / len(margins), 100 * min(margins)))
    print("DBG contact frames (any vertex <2cm)", {key: sum(1 for V in Vs[key][:N] if (V[:, 2] < GROUND_TOL).any()) for key in LIMBS},
          "rest_minz_cm", {key: round(LIMBS[key].rest_minz * 100, 2) for key in LIMBS},
          "min_vertex_z_cm", {key: round(min(float(V[:, 2].min()) for V in Vs[key]) * 100, 2) for key in LIMBS})
    print("DBG max |delta| per limb", {key: [round(float(np.abs([d[i] for d in LIMBS[key].delta.values()]).max()), 3)
                                           for i in range(7)] for key in LIMBS})

    # self-checks of my FK / skinning against Blender's evaluated pose
    for f in (1, 9, 17, 24):
        sc.frame_set(f)
        bpy.context.view_layer.update()
        e = 0.0
        for n in order:
            pm = rig.pose.bones[n].matrix
            e = max(e, (pm.translation - frames_M[f][n].translation).length)
        dg = bpy.context.evaluated_depsgraph_get()
        me = body.evaluated_get(dg).to_mesh()
        ev = max(float(np.abs(np.array([me.vertices[i].co for i in LIMBS[key].zone['idx']]) - Vs[key][f - 1]).max())
                 for key in LIMBS)
        body.evaluated_get(dg).to_mesh_clear()
        print("DBG fk_check frame %d max_head_err=%.6f skin_err=%.6f" % (f, e, ev))
    sc.frame_set(1)


build()
