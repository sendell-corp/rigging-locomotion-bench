"""Hexapod RUN cycle (tripod gait), baked into one Action named 'run'.

The legs are solved with an analytic-free numeric IK written here (no constraints needed):
the ankle (tarsus tail) of every planted foot moves exactly backwards at SPEED relative to
the armature, so when the harness moves the armature forward at SPEED the feet stay put.
"""
import bpy
import math
import numpy as np
from mathutils import Matrix, Vector, Quaternion, Euler

# ----------------------------------------------------------------------------- parameters
N = 16                  # frames per cycle (0.67 s)
STANCE = 7              # frames a foot is on the ground (duty 7/16, a short aerial phase is allowed)
STRIDE = 0.44           # m of foot travel in the body frame during stance
FPS = 24.0
SPEED = STRIDE * FPS / STANCE          # m/s
LIFT = 0.14             # swing clearance of the ankle
DROP = 0.13             # crouched body height
BOB = 0.018
Z_ANKLE = 0.065         # ankle (tarsus tail) height while planted (rest ~0.063-0.067)
A_MID = (STANCE / 2.0) / N             # cycle phase of mid-stance of tripod A

deg = math.radians
TWO_PI = 2.0 * math.pi

rig = bpy.data.objects['rig']
arm = rig.data
REST = {b.name: b.matrix_local.copy() for b in arm.bones}
PAR = {b.name: (b.parent.name if b.parent else None) for b in arm.bones}
LEN = {b.name: b.length for b in arm.bones}
REL = {n: ((REST[PAR[n]].inverted() @ REST[n]) if PAR[n] else REST[n].copy()) for n in REST}


def R4(q):
    return q.to_matrix().to_4x4()


def rot_arm(name, pitch=0.0, yaw=0.0, roll=0.0):
    """Quaternion (bone basis) giving an armature-axis rotation (pitch X, roll Y, yaw Z) about the bone head."""
    Rarm = Euler((pitch, roll, yaw), 'XYZ').to_matrix()
    Rr = REST[name].to_3x3()
    q = (Rr.inverted() @ Rarm @ Rr).to_quaternion()
    return q


# ----------------------------------------------------------------------------- body motion
def body_pose(k):
    """Basis (loc, quat) for all non-leg bones at (float) frame index k."""
    ph = k / N
    a = TWO_PI * (ph - A_MID)           # one period per cycle, 0 at mid-stance of tripod A
    out = {}

    # root (thorax): crouch, spring-like bob (lowest at mid-stance), sway, roll, yaw, forward lean
    dz = -DROP - BOB * math.cos(2 * a)
    dx = 0.015 * math.cos(a)
    dy = 0.006 * math.sin(2 * a)
    pitch = deg(3.5) + deg(1.2) * math.sin(2 * a)
    roll = deg(2.5) * math.cos(a)
    yaw = deg(3.0) * math.sin(a)
    c = Vector((0.0, 0.05, 0.85))
    D = (Matrix.Translation((dx, dy, dz)) @ Matrix.Translation(c)
         @ Euler((pitch, roll, yaw), 'XYZ').to_matrix().to_4x4() @ Matrix.Translation(-c))
    B = REST['thorax'].inverted() @ D @ REST['thorax']
    out['thorax'] = (B.to_translation(), B.to_quaternion())

    out['prothorax'] = (None, rot_arm('prothorax', pitch=-deg(1.2) * math.sin(2 * a), yaw=-deg(1.5) * math.sin(a)))
    out['metathorax'] = (None, rot_arm('metathorax', pitch=deg(1.0) * math.sin(2 * a), yaw=deg(1.5) * math.sin(a)))

    # head stays steadier than the body
    dyn_p = deg(1.2) * math.sin(2 * a)
    out['neck'] = (None, rot_arm('neck', pitch=-0.7 * dyn_p - deg(1.0), yaw=-0.5 * yaw))
    out['head'] = (None, rot_arm('head', pitch=-0.3 * dyn_p - deg(1.5), yaw=-0.3 * yaw))

    # abdomen trails the thorax
    for i in range(1, 5):
        lag = 0.8 * i
        out['abdomen_%d' % i] = (None, rot_arm('abdomen_%d' % i,
                                               pitch=deg(2.2) * math.sin(2 * a - lag) + deg(0.8),
                                               yaw=deg(2.8) * math.sin(a - lag)))
    # antennae: streamed whips, lagging along the chain
    for s, sign in (('L', 1.0), ('R', -1.0)):
        for i in range(1, 7):
            lag = 0.55 * i
            out['antenna_%d.%s' % (i, s)] = (None, rot_arm(
                'antenna_%d.%s' % (i, s),
                pitch=deg(1.2 + 0.4 * i) * math.sin(2 * a - lag) + deg(1.0),
                yaw=sign * deg(1.0 + 0.4 * i) * math.sin(a - lag + 0.5)))
        # mandibles chatter slightly
        out['mandible_1.' + s] = (None, rot_arm('mandible_1.' + s, yaw=sign * deg(3.0) * (math.sin(2 * a) - 0.3)))
        out['mandible_2.' + s] = (None, rot_arm('mandible_2.' + s, yaw=sign * deg(4.0) * (math.sin(2 * a - 0.6) - 0.3)))
    return out


# ----------------------------------------------------------------------------- leg IK
def rv_quat(v):
    a = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if a < 1e-12:
        return Quaternion((1.0, 0.0, 0.0, 0.0))
    return Quaternion((v[0] / a, v[1] / a, v[2] / a), a)


def fk(P0, chain, x):
    M = P0
    mats = []
    for i, n in enumerate(chain):
        M = M @ REL[n] @ R4(rv_quat(x[3 * i:3 * i + 3]))
        mats.append(M)
    return mats


def tip(P0, chain, x):
    M = fk(P0, chain, x)[-1]
    return M @ Vector((0.0, LEN[chain[-1]], 0.0))


WREG = np.array([1.5, 0.4, 1.5,   1.0, 3.0, 1.0,   1.0, 3.0, 1.0,   1.0, 3.0, 1.0])


def solve_ik(P0, chain, target, x0, iters=120):
    x = x0.copy()
    tgt = np.array(target)
    err = 0.0
    for _ in range(iters):
        base = np.array(tip(P0, chain, x))
        e = base - tgt
        err = float(np.linalg.norm(e))
        J = np.zeros((3, 12))
        for j in range(12):
            xp = x.copy()
            xp[j] += 1e-5
            J[:, j] = (np.array(tip(P0, chain, xp)) - base) / 1e-5
        Jp = J.T @ np.linalg.inv(J @ J.T + 1e-6 * np.eye(3))
        Nn = np.eye(12) - Jp @ J
        dx = -Jp @ e - 0.5 * (Nn @ (WREG * x))
        m = float(np.max(np.abs(dx)))
        if m > 0.2:
            dx *= 0.2 / m
        x = x + dx
        if err < 1e-7 and m < 1e-6:
            break
    for _ in range(12):                      # final exact position fix (no regularisation)
        base = np.array(tip(P0, chain, x))
        e = base - tgt
        if np.linalg.norm(e) < 1e-8:
            break
        J = np.zeros((3, 12))
        for j in range(12):
            xp = x.copy()
            xp[j] += 1e-5
            J[:, j] = (np.array(tip(P0, chain, xp)) - base) / 1e-5
        x = x - J.T @ np.linalg.inv(J @ J.T + 1e-9 * np.eye(3)) @ e
    base = np.array(tip(P0, chain, x))
    return x, float(np.linalg.norm(base - tgt))


# ----------------------------------------------------------------------------- foot trajectories
HIP_Y = {'front': -0.28, 'mid': -0.06, 'back': 0.205}
CENTER = {'front': -0.18, 'mid': 0.0, 'back': 0.19}          # stance centre relative to hip (y)
FOOT_X = {'front': 0.22, 'mid': 0.34, 'back': 0.32}
# tripod A = L front, R mid, L back (phase 0); tripod B the others (phase N/2)
PHASE = {('front', 'L'): 0, ('mid', 'R'): 0, ('back', 'L'): 0,
         ('front', 'R'): N // 2, ('mid', 'L'): N // 2, ('back', 'R'): N // 2}
BODY_PARENT = {'front': 'prothorax', 'mid': 'thorax', 'back': 'metathorax'}


def swing_table():
    """Forward displacement of the foot (body frame) at each swing sample, j = 0..T.

    The foot leaves the ground moving backwards at the stance speed and lands the same way; in between it
    accelerates then decelerates at a constant, minimal rate (smallest possible frame-to-frame acceleration)."""
    T = N - STANCE
    d = STRIDE / STANCE                      # backward step per frame while planted
    g = [1.0] * ((T + 1) // 2) + ([0.0] if T % 2 == 0 else []) + [-1.0] * ((T + 1) // 2)
    g = g[:T + 1]
    ramp, acc = [], 0.0
    for j in range(T):                       # step j+1 = s0 + A * (g_0 + ... + g_j)
        acc += g[j]
        ramp.append(acc)
    A = (STRIDE + T * d) / sum(ramp)
    F, f = [0.0], 0.0
    for r in ramp:
        f += -d + A * r
        F.append(f)
    return F


SWING_F = swing_table()


def foot_target(pos, side, k):
    ph = PHASE[(pos, side)]
    u = (k - ph) % N
    yc = HIP_Y[pos] + CENTER[pos]
    x = FOOT_X[pos] * (1.0 if side == 'L' else -1.0)
    S = STRIDE
    if u <= STANCE:
        y = yc - S / 2.0 + S * (u / STANCE)
        z = Z_ANKLE
        c = 1.0
    else:
        j = int(round(u - STANCE))
        w = j / float(N - STANCE)
        y = yc + S / 2.0 - SWING_F[j]
        z = Z_ANKLE + LIFT * math.sin(math.pi * w) ** 1.5
        c = 1.0 - 0.3 * math.sin(math.pi * w)
    return Vector((x, y, z)), c


# ----------------------------------------------------------------------------- build the animation
series = {}      # bone -> list of (loc|None, quat) for k = 0..N


def put(name, k, loc, q):
    lst = series.setdefault(name, [None] * (N + 1))
    if k > 0 and lst[k - 1] is not None:
        if lst[k - 1][1].dot(q) < 0:
            q = -q
    lst[k] = (loc, q.copy())


warm = {}
worst = 0.0
for k in range(N):
    body = body_pose(float(k))
    for n, (loc, q) in body.items():
        put(n, k, loc, q)
    # pose matrices of the leg parents
    Pth = REL['thorax'] @ Matrix.Translation(body['thorax'][0]) @ R4(body['thorax'][1])
    Ppro = Pth @ REL['prothorax'] @ R4(body['prothorax'][1])
    Pmet = Pth @ REL['metathorax'] @ R4(body['metathorax'][1])
    PB = {'prothorax': Ppro, 'thorax': Pth, 'metathorax': Pmet}
    for (pos, side), _ph in PHASE.items():
        chain = ['coxa_%s.%s' % (pos, side), 'femur_%s.%s' % (pos, side),
                 'tibia_%s.%s' % (pos, side), 'tarsus_%s.%s' % (pos, side)]
        foot = 'foot_%s.%s' % (pos, side)
        target, cw = foot_target(pos, side, float(k))
        x0 = warm.get((pos, side), np.zeros(12))
        x, err = solve_ik(PB[BODY_PARENT[pos]], chain, target, x0, iters=400 if k == 0 else 150)
        warm[(pos, side)] = x
        worst = max(worst, err)
        for i, n in enumerate(chain):
            put(n, k, None, rv_quat(x[3 * i:3 * i + 3]))
        # keep the foot flat on the ground while planted, relaxed in the air
        Mt = fk(PB[BODY_PARENT[pos]], chain, x)[-1]
        Rpf = Mt.to_3x3() @ REL[foot].to_3x3()
        q_flat = (Rpf.inverted() @ REST[foot].to_3x3()).to_quaternion()
        if q_flat.w < 0:
            q_flat = -q_flat
        q_foot = Quaternion((1.0, 0.0, 0.0, 0.0)).slerp(q_flat, cw)
        put(foot, k, None, q_foot)
print("IK worst residual (m): %.2e" % worst)

# loop closure: last key == first key
for n, lst in series.items():
    lst[N] = (lst[0][0], lst[0][1].copy())

# ----------------------------------------------------------------------------- write the action
for a in list(bpy.data.actions):
    if a.name == 'run':
        bpy.data.actions.remove(a)
act = bpy.data.actions.new('run')
if rig.animation_data is None:
    rig.animation_data_create()
rig.animation_data.action = act
for n, lst in series.items():
    for i in range(4):
        fc = act.fcurves.new('pose.bones["%s"].rotation_quaternion' % n, index=i, action_group=n)
        fc.keyframe_points.add(N + 1)
        for kk, (loc, q) in enumerate(lst):
            kp = fc.keyframe_points[kk]
            kp.co = (1 + kk, q[i])
            kp.interpolation = 'LINEAR'
        fc.update()
    if lst[0][0] is not None:
        for i in range(3):
            fc = act.fcurves.new('pose.bones["%s"].location' % n, index=i, action_group=n)
            fc.keyframe_points.add(N + 1)
            for kk, (loc, q) in enumerate(lst):
                kp = fc.keyframe_points[kk]
                kp.co = (1 + kk, loc[i])
                kp.interpolation = 'LINEAR'
            fc.update()
act.use_frame_range = True
act.frame_start = 1
act.frame_end = 1 + N
act["speed_mps"] = SPEED
sc = bpy.context.scene
sc.frame_start = 1
sc.frame_end = N
sc.render.fps = 24
