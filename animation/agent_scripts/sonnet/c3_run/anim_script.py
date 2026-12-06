"""Centaur run cycle (diagonal trot with a short flight phase), baked to keyframes.

blender -b rig.blend -P anim_script.py
Creates the action 'run' on armature 'rig': 14-frame in-place loop, speed_mps = 2.6.
The legs are solved with a small analytic/numeric IK written here (no constraints are used),
then every bone transform is keyed on every frame.
"""
import math
import bpy
import numpy as np
from mathutils import Matrix, Vector, Quaternion

N = 14                 # frames per cycle (frames 1..15, frame 15 == frame 1)
FPS = 24
SPEED = 2.6            # m/s, harness moves the object at -Y
STANCE = 5             # frames on the ground per foot (s = 0..4)
STEP = SPEED / FPS     # object-space foot travel per frame while planted
TAU = 2.0 * math.pi

rig = bpy.data.objects['rig']
body = bpy.data.objects['body']
abones = rig.data.bones
REST = {b.name: b.matrix_local.copy() for b in abones}
PARENT = {b.name: (b.parent.name if b.parent else None) for b in abones}
RR = {n: m.to_3x3() for n, m in REST.items()}
HEAD = {b.name: b.head_local.copy() for b in abones}
TAIL = {b.name: b.tail_local.copy() for b in abones}


def rx(a): return Matrix.Rotation(a, 3, 'X')
def ry(a): return Matrix.Rotation(a, 3, 'Y')
def rz(a): return Matrix.Rotation(a, 3, 'Z')


def euler(x=0.0, y=0.0, z=0.0):
    return rz(z) @ ry(y) @ rx(x)


def quat_from_E(name, E):
    """E: rotation expressed in rest-aligned (armature) axes, applied on top of the parent's deformation."""
    return (RR[name].inverted() @ E @ RR[name]).to_quaternion()


def pose_matrices(basis):
    Mp = {}

    def get(n):
        if n in Mp:
            return Mp[n]
        loc, q = basis.get(n, (Vector((0, 0, 0)), Quaternion()))
        B = Matrix.Translation(loc) @ q.to_matrix().to_4x4()
        p = PARENT[n]
        m = REST[n] @ B if p is None else get(p) @ (REST[p].inverted() @ REST[n]) @ B
        Mp[n] = m
        return m
    for n in REST:
        get(n)
    return Mp


# ----------------------------------------------------------------------------- gait definition
LEGS = {
    'FL': dict(ch=['fore_upper.L', 'fore_lower.L', 'fore_cannon.L', 'fore_hoof.L', 'fore_toe.L'], par='spine3',
               fore=True, td=0, yc=-0.66),
    'FR': dict(ch=['fore_upper.R', 'fore_lower.R', 'fore_cannon.R', 'fore_hoof.R', 'fore_toe.R'], par='spine3',
               fore=True, td=N // 2, yc=-0.66),
    'HL': dict(ch=['hind_thigh.L', 'hind_shin.L', 'hind_cannon.L', 'hind_hoof.L', 'hind_toe.L'], par='pelvis',
               fore=False, td=N // 2, yc=0.40),
    'HR': dict(ch=['hind_thigh.R', 'hind_shin.R', 'hind_cannon.R', 'hind_hoof.R', 'hind_toe.R'], par='pelvis',
               fore=False, td=0, yc=0.40),
}
SWING = N - STANCE + 1                                           # intervals from lift-off to next touchdown
MID = (STANCE - 1) / 2.0                                         # mid-stance frame
SPAN = STEP * (STANCE - 1)
SWAY = 0.077           # lateral body shift over the stance diagonal (m)
SWAY_BIAS = 0.0


def hermite(t, p0, m0, p1, m1):
    t2, t3 = t * t, t * t * t
    return (2 * t3 - 3 * t2 + 1) * p0 + (t3 - 2 * t2 + t) * m0 + (-2 * t3 + 3 * t2) * p1 + (t3 - t2) * m1


def foot_state(leg, k):
    """-> (y, lift_height, envelope b in 0..1) of the toe-head target, object space."""
    s = (k - leg['td']) % N
    y_td = leg['yc'] - SPAN / 2
    if s < STANCE:
        return y_td + STEP * s, 0.0, 0.0
    kp = s - (STANCE - 1)                      # 1 .. SWING-1
    tau = kp / SWING
    # swing path is a minimum-jerk move in the ground frame: zero ground speed at lift-off and touchdown,
    # so the object-space foot keeps moving at the belt speed there (no skid, no pop)
    mj = tau ** 3 * (10 - 15 * tau + 6 * tau * tau)
    y = y_td + SPAN - (SPAN + STEP * SWING) * mj + STEP * kp
    b = (math.sin(math.pi * tau) ** 2) ** 0.8
    return y, b * (0.13 if leg['fore'] else 0.12), b


# ----------------------------------------------------------------------------- body (everything but the legs)
def body_E(k):
    u = (k % N) / N
    E = {}
    bounce = math.cos(2 * TAU * (u - MID / N))            # +1 at mid-stance, -1 at flight
    dz = -0.085 - 0.03 * bounce
    pitch = -0.02 * math.sin(2 * TAU * (u - MID / N))
    side_sw = math.cos(TAU * (u - MID / N))               # +1 over the FL/HR diagonal, -1 over FR/HL
    roll = 0.015 * side_sw
    yaw_p = 0.035 * math.sin(TAU * (u - MID / N))
    dx = SWAY * side_sw + SWAY_BIAS                        # keeps the centre of mass over the supporting diagonal
    pelvis_M = (Matrix.Translation((dx, 0.0, dz)) @ Matrix.Translation(Vector((0, 0.35, 1.15))) @
                euler(pitch, roll, yaw_p).to_4x4() @ Matrix.Translation(Vector((0, -0.35, -1.15))))
    # spine: slight flex and counter yaw so the shoulders twist against the hips
    E['spine1'] = euler(0.010 * math.cos(2 * TAU * u), 0.0, -0.02 * math.sin(TAU * (u - MID / N)))
    E['spine2'] = euler(0.012 * math.cos(2 * TAU * u + 0.6), 0.0, -0.025 * math.sin(TAU * (u - MID / N)))
    E['spine3'] = euler(0.012 * math.cos(2 * TAU * u + 1.2), 0.0, -0.03 * math.sin(TAU * (u - MID / N)))
    # human torso: lean forward, twist with the arms
    tw = -0.09 * math.cos(TAU * (u - 0.5))
    E['torso1'] = euler(0.10, 0.0, tw * 0.35)
    E['torso2'] = euler(0.03, 0.0, tw * 0.35)
    E['torso3'] = euler(0.02, 0.0, tw * 0.30)
    E['neck1'] = euler(-0.04 + 0.015 * math.cos(2 * TAU * u + 0.5), 0.0, -tw * 0.3)
    E['neck2'] = euler(-0.04 + 0.010 * math.cos(2 * TAU * u + 0.9), 0.0, -tw * 0.3)
    E['head'] = euler(-0.06 - 0.5 * pitch, 0.0, -tw * 0.4)
    # arms: swing against the same-side foreleg, elbows bent
    for side, ph in (('L', 0.5), ('R', 0.0)):
        sw = -math.cos(TAU * (u - ph))                     # -1 = fully forward
        E['clavicle.' + side] = euler(0.0, 0.0, 0.0)
        E['arm_upper.' + side] = euler(0.45 * sw + 0.10, (0.12 if side == 'L' else -0.12), 0.0)
        E['arm_lower.' + side] = euler(-1.00 - 0.25 * sw, 0.0, 0.0)
        E['hand.' + side] = euler(-0.15, 0.0, 0.0)
    # tail: lifted, waves sideways and flicks with the bounce
    for i, n in enumerate(['tail1', 'tail2', 'tail3', 'tail4', 'tail_end']):
        lift = 0.30 if i == 0 else 0.05
        E[n] = euler(lift + 0.07 * math.cos(2 * TAU * (u - MID / N) - 0.7 * i),
                     0.0, 0.16 * math.sin(TAU * u - 0.6 * i))
    return E, pelvis_M


# ----------------------------------------------------------------------------- leg IK
class LegSolver:
    def __init__(self, leg):
        self.leg = leg
        ch = leg['ch']
        self.ch = ch
        self.P0 = HEAD[ch[0]].copy()
        self.v = [TAIL[n] - HEAD[n] for n in ch[:4]]
        self.p = np.zeros(4)           # alpha, tU, tL, tC
        self.toe_head = HEAD[ch[4]].copy()

    def fk(self, p, Dh):
        a, tu, tl, tc = p
        D = ry(a) @ rx(tu)
        pos = self.P0 + D @ self.v[0]
        D = D @ rx(tl)
        pos = pos + D @ self.v[1]
        D = D @ rx(tc)
        pos = pos + D @ self.v[2]
        return pos + Dh @ self.v[3], D

    def solve(self, Tb, Dh, pref, lo):
        w_pos = 2000.0
        wp = np.array([0.4, 0.05, 0.08, 0.08])

        def res(p):
            pos, _ = self.fk(p, Dh)
            r = [w_pos * (pos[i] - Tb[i]) for i in range(3)]
            r += list(wp * (p - pref))
            for i in (2, 3):
                if p[i] < lo[i]:
                    r.append(6.0 * (p[i] - lo[i]))
                else:
                    r.append(0.0)
            return np.array(r)
        p = self.p.copy()
        lam = 1e-2
        r = res(p)
        cost = float(r @ r)
        for _ in range(120):
            J = np.zeros((len(r), 4))
            for j in range(4):
                dp = np.zeros(4)
                dp[j] = 1e-5
                J[:, j] = (res(p + dp) - r) / 1e-5
            A = J.T @ J + lam * np.eye(4)
            step = np.linalg.solve(A, -J.T @ r)
            pn = p + step
            rn = res(pn)
            cn = float(rn @ rn)
            if cn < cost:
                p, r, cost = pn, rn, cn
                lam = max(lam * 0.4, 1e-7)
                if np.abs(step).max() < 1e-7:
                    break
            else:
                lam *= 4.0
        self.p = p
        pos, D = self.fk(p, Dh)
        return p, (pos - Tb).length


def leg_E(sol, p, Dh):
    a, tu, tl, tc = p
    D_U = ry(a) @ rx(tu)
    D_C = D_U @ rx(tl) @ rx(tc)
    out = {sol.ch[0]: D_U, sol.ch[1]: rx(tl), sol.ch[2]: rx(tc), sol.ch[3]: D_C.inverted() @ Dh, sol.ch[4]: Matrix.Identity(3)}
    return out


def build():
    solvers = {k: LegSolver(v) for k, v in LEGS.items()}
    data = {}            # name -> list of (loc, quat) per frame 0..N
    worst = 0.0
    for kk in range(2 * N):                 # two passes: warm start, keep second
        k = kk % N
        E, pelvis_M = body_E(k)
        basis = {}
        # pelvis_M is the rigid frame F (rest -> posed); posed pelvis = F @ rest = rest @ B
        B = REST['pelvis'].inverted() @ pelvis_M @ REST['pelvis']
        basis['pelvis'] = (B.to_translation(), B.to_quaternion())
        for n in ('spine1', 'spine2', 'spine3'):
            basis[n] = (Vector((0, 0, 0)), quat_from_E(n, E[n]))
        Mp = pose_matrices(basis)
        for key, leg in LEGS.items():
            sol = solvers[key]
            par = leg['par']
            F = Mp[par] @ REST[par].inverted()
            y, h, b = foot_state(leg, k)
            tw = Vector((sol.toe_head.x, y, sol.toe_head.z + h))
            Tb = F.inverted() @ tw
            delta = (0.9 if leg['fore'] else 0.8) * b
            Dh = F.to_3x3().inverted() @ rx(delta)
            if leg['fore']:
                pref = np.array([0.0, 0.0, 1.3 * b, 0.3 * b])
                lo = [0, 0, 0.0, -0.1]
            else:
                pref = np.array([0.0, 0.0, 0.7 * b, 1.0 * b])
                lo = [0, 0, 0.0, -9.0]
            p, err = sol.solve(Tb, Dh, pref, lo)
            if kk >= N:
                worst = max(worst, err)
                for n, Em in leg_E(sol, p, Dh).items():
                    E[n] = Em
        if kk < N:
            continue
        for n in REST:
            if n == 'pelvis':
                data.setdefault(n, []).append(basis['pelvis'])
            else:
                data.setdefault(n, []).append((Vector((0, 0, 0)), quat_from_E(n, E.get(n, Matrix.Identity(3)))))
    print("IK worst position error (m): %.5f" % worst)
    for n in data:
        data[n].append(data[n][0])
    return data


def key_action(data):
    act = bpy.data.actions.new('run')
    rig.animation_data_create()
    rig.animation_data.action = act
    for n, series in data.items():
        # quaternion continuity
        qs = []
        prev = None
        for loc, q in series:
            q = q.copy()
            if prev is not None and q.dot(prev) < 0:
                q.negate()
            qs.append(q)
            prev = q
        qs[-1] = qs[0].copy()
        chans = [('rotation_quaternion', i, [q[i] for q in qs]) for i in range(4)]
        if n == 'pelvis':
            chans += [('location', i, [s[0][i] for s in series]) for i in range(3)]
        for prop, idx, vals in chans:
            fc = act.fcurves.new('pose.bones["%s"].%s' % (n, prop), index=idx, action_group=n)
            fc.keyframe_points.add(len(vals))
            for j, val in enumerate(vals):
                kp = fc.keyframe_points[j]
                kp.co = (1 + j, val)
                kp.interpolation = 'LINEAR'
                kp.handle_left_type = kp.handle_right_type = 'VECTOR'
                kp.handle_left = (1 + j - 0.3, val)
                kp.handle_right = (1 + j + 0.3, val)
            fc.update()
    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    act['speed_mps'] = SPEED
    try:
        act.use_cyclic = True
    except Exception:
        pass
    sc = bpy.context.scene
    sc.render.fps = FPS
    sc.frame_start = 1
    sc.frame_end = 1 + N
    return act


data = build()
key_action(data)
bpy.context.scene.frame_set(1)
