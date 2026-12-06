"""Hexapod in-place walk cycle (alternating tripod), baked to pose-bone keyframes.

Run:  blender -b rig.blend -P anim_script.py
Creates Action "walk" (frames 1..1+N, 24 fps) on armature 'rig'.

Method: all poses are computed analytically with a small forward-kinematics model of
the armature (rest matrices -> pose matrices) and a null-space IK for each leg that
plants the tarsus tip on prescribed foot paths.  Only quaternion / location channels
of pose bones are keyed, so nothing needs to be baked afterwards.
"""
import math
import bpy
import numpy as np
from mathutils import Matrix, Vector, Quaternion

# ----------------------------------------------------------------------------- parameters
N = 24                 # frames in the loop (frame 1 .. 1+N, pose(1+N) == pose(1))
FPS = 24
SPEED = 0.5            # m/s, declared stride speed
BETA = 0.60            # duty factor (fraction of the cycle a foot is on the ground)
DROP = 0.09            # body lowered with respect to the rest pose (m)
LIFT = 0.10            # swing clearance of the toe tip (m)
Z_TOE = 0.035          # toe-tail height while planted (rest value)
TWO_PI = 2.0 * math.pi
T_CYCLE = N / FPS
EXC = SPEED * BETA * T_CYCLE            # fore-aft excursion of a foot in the body frame

HOME = {   # planted-foot centre (x, y) of the toe tail, armature space
    ('front', 'L'): (0.22, -0.38), ('front', 'R'): (-0.22, -0.38),
    ('mid', 'L'): (0.36, -0.02),   ('mid', 'R'): (-0.36, -0.02),
    ('back', 'L'): (0.32, 0.36),   ('back', 'R'): (-0.32, 0.36),
}
# tripod A: front-L, mid-R, back-L ; tripod B: the others (half a cycle later)
PHASE = {('front', 'L'): 0.0, ('mid', 'R'): 0.0, ('back', 'L'): 0.0,
         ('front', 'R'): 0.5, ('mid', 'L'): 0.5, ('back', 'R'): 0.5}

rig = bpy.data.objects['rig']
bones = rig.data.bones
I4 = Matrix.Identity(4)
D2R = math.pi / 180.0


def depth(b):
    d = 0
    while b.parent:
        b = b.parent
        d += 1
    return d


ORDER = [b.name for b in sorted(bones, key=depth)]
REST = {b.name: b.matrix_local.copy() for b in bones}
PARENT = {b.name: (b.parent.name if b.parent else None) for b in bones}
LENGTH = {b.name: b.length for b in bones}
RL = {n: (REST[PARENT[n]].inverted() @ REST[n]) if PARENT[n] else REST[n].copy() for n in ORDER}


def pose_all(bases):
    P = {}
    for n in ORDER:
        par = PARENT[n]
        P[n] = (P[par] if par else I4) @ RL[n] @ bases.get(n, I4)
    return P


def rot_arm(yaw=0.0, pitch=0.0, roll=0.0):
    """Armature-space rotation: Rz(yaw) @ Ry(roll) @ Rx(pitch)  (radians)."""
    return (Matrix.Rotation(yaw, 3, 'Z') @ Matrix.Rotation(roll, 3, 'Y') @
            Matrix.Rotation(pitch, 3, 'X'))


def local_basis(name, D3, d=None):
    """Basis matrix of bone `name` that applies armature-space rotation D3 (about the bone
    head) and armature-space shift d, assuming the parents are not rotated."""
    R = REST[name].to_3x3()
    q = (R.inverted() @ D3 @ R).to_quaternion()
    B = q.to_matrix().to_4x4()
    if d is not None:
        B = Matrix.Translation(R.inverted() @ Vector(d)) @ B
    return B


def expm(v):
    a = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if a < 1e-12:
        return I4.copy()
    return Quaternion((v[0] / a, v[1] / a, v[2] / a), a).to_matrix().to_4x4()


# ----------------------------------------------------------------------------- legs
LEGS = {}
for pos in ('front', 'mid', 'back'):
    for side in ('L', 'R'):
        names = ['%s_%s.%s' % (p, pos, side) for p in ('coxa', 'femur', 'tibia', 'tarsus', 'foot', 'toe')]
        key = (pos, side)
        toe_tail_rest = REST[names[5]] @ Vector((0, LENGTH[names[5]], 0))
        tars_tail_rest = REST[names[3]] @ Vector((0, LENGTH[names[3]], 0))
        LEGS[key] = {
            'names': names,
            'parent': PARENT[names[0]],
            'off': toe_tail_rest - tars_tail_rest,    # toe tail - tarsus tail with the rest foot orientation
        }


def tarsus_pose(P0, names, r):
    M = P0
    for i in range(4):
        M = M @ RL[names[i]] @ expm(r[3 * i:3 * i + 3])
    return M


def tip(P0, names, r):
    M = tarsus_pose(P0, names, r)
    return np.array(M @ Vector((0, LENGTH[names[3]], 0)))


def solve_leg(P0, names, target, r_ref, r0, iters=120):
    r = np.array(r0, dtype=float)
    h = 1e-5
    for it in range(iters):
        f = tip(P0, names, r)
        e = target - f
        J = np.zeros((3, 12))
        for k in range(12):
            rp = r.copy(); rp[k] += h
            rm = r.copy(); rm[k] -= h
            J[:, k] = (tip(P0, names, rp) - tip(P0, names, rm)) / (2 * h)
        Jp = J.T @ np.linalg.inv(J @ J.T + 1e-7 * np.eye(3))
        dr = Jp @ e + (np.eye(12) - Jp @ J) @ (0.35 * (r_ref - r))
        n = np.linalg.norm(dr)
        if n > 0.15:
            dr *= 0.15 / n
        r = r + dr
        if np.linalg.norm(e) < 1e-7 and n < 1e-7:
            break
    err = np.linalg.norm(target - tip(P0, names, r))
    return r, err


def hermite(p0, p1, m0, m1, s):
    s2, s3 = s * s, s * s * s
    return ((2 * s3 - 3 * s2 + 1) * p0 + (s3 - 2 * s2 + s) * m0 +
            (-2 * s3 + 3 * s2) * p1 + (s3 - s2) * m1)


def foot_target(key, phi):
    """Toe-tail target (armature space) of leg `key` at cycle phase phi in [0,1)."""
    hx, hy = HOME[key]
    outward = 1.0 if key[1] == 'L' else -1.0
    p = (phi - PHASE[key]) % 1.0
    if p < BETA:                                   # stance: foot slides backwards at body speed
        u = p / BETA
        return Vector((hx, hy - EXC / 2 + EXC * u, Z_TOE))
    s = (p - BETA) / (1.0 - BETA)                  # swing
    t_sw = (1.0 - BETA) * T_CYCLE
    m = SPEED * t_sw                               # tangent matches the ground speed at both ends
    y = hermite(hy + EXC / 2, hy - EXC / 2, m, m, s)
    z = Z_TOE + LIFT * math.sin(math.pi * s) ** 0.8
    x = hx + outward * 0.025 * math.sin(math.pi * s)
    return Vector((x, y, z))


# ----------------------------------------------------------------------------- body motion
def body_bases(phi):
    c1 = math.cos(TWO_PI * (phi - 0.3))            # once per cycle, +1 at mid-stance of tripod A
    c2 = math.cos(2 * TWO_PI * (phi - 0.3))        # twice per cycle, +1 at mid-stance of each tripod
    B = {}
    # thorax (root): lowered, bobbing, swaying toward the supporting tripod, slight yaw/roll/pitch
    d = (0.025 * c1, 0.0, -DROP + 0.012 * c2)
    D = rot_arm(yaw=2.5 * D2R * c1, roll=1.2 * D2R * c1,
                pitch=0.8 * D2R * math.cos(2 * TWO_PI * (phi - 0.55)))
    B['thorax'] = local_basis('thorax', D, d)
    B['prothorax'] = local_basis('prothorax', rot_arm(yaw=-1.5 * D2R * c1))
    B['metathorax'] = local_basis('metathorax', rot_arm(yaw=-1.0 * D2R * c1))
    # head keeps looking forward and nods slightly with the bob
    B['neck'] = local_basis('neck', rot_arm(yaw=-0.8 * D2R * c1,
                                            pitch=1.2 * D2R * math.cos(2 * TWO_PI * (phi - 0.3 - 0.08))))
    B['head'] = local_basis('head', rot_arm(yaw=-0.2 * D2R * c1,
                                            pitch=-1.0 * D2R * math.cos(2 * TWO_PI * (phi - 0.3 - 0.12))))
    # abdomen: overlapping action, lagging behind the thorax
    amp_y = [1.5, 2.0, 2.5, 3.0]
    amp_p = [1.2, 1.6, 2.0, 2.4]
    for i in range(4):
        nm = 'abdomen_%d' % (i + 1)
        lag = 0.55 * (i + 1)
        yaw = amp_y[i] * D2R * math.cos(TWO_PI * (phi - 0.3) - lag)
        pitch = amp_p[i] * D2R * math.cos(2 * TWO_PI * (phi - 0.3) - lag)
        B[nm] = local_basis(nm, rot_arm(yaw=yaw, pitch=pitch))
    # antennae: gentle sweeping, wave travelling to the tip, left/right in antiphase
    for side, sg in (('L', 1.0), ('R', -1.0)):
        for i in range(1, 7):
            nm = 'antenna_%d.%s' % (i, side)
            ph = TWO_PI * phi - 0.6 * i
            yaw = sg * 3.0 * D2R * math.sin(ph) + 0.0
            pitch = 2.5 * D2R * math.sin(2 * TWO_PI * phi - 0.7 * i + (0.0 if side == 'L' else 1.3))
            B[nm] = local_basis(nm, rot_arm(yaw=yaw, pitch=pitch))
    # mandibles: tiny rhythmic opening
    for side, sg in (('L', -1.0), ('R', 1.0)):
        op = 0.5 * (1 + math.sin(2 * TWO_PI * phi + (0.0 if side == 'L' else 0.8)))
        B['mandible_1.' + side] = local_basis('mandible_1.' + side, rot_arm(roll=sg * 5.0 * D2R * op))
        B['mandible_2.' + side] = local_basis('mandible_2.' + side, rot_arm(roll=sg * 3.0 * D2R * op))
    return B


# ----------------------------------------------------------------------------- home pose (IK reference)
B0 = body_bases(0.3)
P_home = pose_all(B0)
R_REF = {}
for key, leg in LEGS.items():
    hx, hy = HOME[key]
    tgt = Vector((hx, hy, Z_TOE)) - leg['off']
    r, err = solve_leg(P_home[leg['parent']], leg['names'], np.array(tgt), np.zeros(12), np.zeros(12), iters=400)
    R_REF[key] = r
    print("home IK %s err=%.2e" % (key, err))

# ----------------------------------------------------------------------------- solve all frames
def solve_frame(phi, prev):
    bases = body_bases(phi)
    Pb = pose_all(bases)
    out = {}
    worst = 0.0
    for key, leg in LEGS.items():
        names = leg['names']
        tgt = foot_target(key, phi) - leg['off']
        r, err = solve_leg(Pb[leg['parent']], names, np.array(tgt), R_REF[key], prev[key])
        worst = max(worst, err)
        out[key] = r
        M = Pb[leg['parent']]
        for i in range(4):
            bases[names[i]] = expm(r[3 * i:3 * i + 3])
        # foot and toe keep their rest orientation in armature space (rigid planted foot)
        Pt = tarsus_pose(Pb[leg['parent']], names, r)
        Rpar = (Pt @ RL[names[4]]).to_3x3()
        Bf = (Rpar.inverted() @ REST[names[4]].to_3x3()).to_4x4()
        bases[names[4]] = Bf
        Pf = Pt @ RL[names[4]] @ Bf
        Rpar = (Pf @ RL[names[5]]).to_3x3()
        bases[names[5]] = (Rpar.inverted() @ REST[names[5]].to_3x3()).to_4x4()
    return bases, out, worst


prev = {k: R_REF[k].copy() for k in LEGS}
for warm in range(2):                       # second pass starts from the end of the first: periodic solution
    frames_bases = []
    worst_all = 0.0
    for f in range(N):
        bases, prev, w = solve_frame(f / N, prev)
        frames_bases.append(bases)
        worst_all = max(worst_all, w)
print("IK worst position error: %.2e m" % worst_all)
frames_bases.append(frames_bases[0])        # frame 1+N == frame 1


# ----------------------------------------------------------------------------- self check (own metrics)
world = {}
for key, leg in LEGS.items():
    ws = []
    for f in range(N + 1):
        P = pose_all(frames_bases[f])
        nm = leg['names'][5]
        ws.append(np.array(P[nm] @ Vector((0, LENGTH[nm], 0))))
    world[key] = np.array(ws)
zmin = min(w[:, 2].min() for w in world.values())
print("min toe-tail z: %.4f" % zmin)
for key, w in world.items():
    stance = [f for f in range(N) if ((f / N - PHASE[key]) % 1.0) < BETA - 1e-9]
    xs, ys = [], []
    for f in stance:
        xs.append(w[f, 0]); ys.append(w[f, 1] + SPEED * f / FPS * 1.0)   # armature moves -Y at SPEED => add back
    # world y = armature y - SPEED*t  ->  planted foot has constant (y_arm - SPEED t)
    wy = [w[f, 1] - SPEED * f / FPS for f in stance]
    print("leg %s stance frames=%d  x-range=%.4f  worldY-range=%.4f" % (key, len(stance), max(xs) - min(xs), max(wy) - min(wy)))

# ----------------------------------------------------------------------------- write action
if 'walk' in bpy.data.actions:
    bpy.data.actions.remove(bpy.data.actions['walk'])
act = bpy.data.actions.new('walk')
rig.animation_data_create()
rig.animation_data.action = act

frame_nums = list(range(1, N + 2))
animated = [n for n in ORDER if any(n in fb for fb in frames_bases)]
for nm in animated:
    qs, ls = [], []
    for fb in frames_bases:
        B = fb.get(nm, I4)
        q = B.to_quaternion()
        if qs and q.dot(qs[-1]) < 0:
            q = -q
        qs.append(q)
        ls.append(B.to_translation())
    qs[-1] = qs[0].copy()
    for i in range(4):
        fc = act.fcurves.new(data_path='pose.bones["%s"].rotation_quaternion' % nm, index=i, action_group=nm)
        for fr, q in zip(frame_nums, qs):
            fc.keyframe_points.insert(fr, q[i], options={'FAST'})
        fc.update()
    if nm == 'thorax':
        for i in range(3):
            fc = act.fcurves.new(data_path='pose.bones["%s"].location' % nm, index=i, action_group=nm)
            for fr, l in zip(frame_nums, ls):
                fc.keyframe_points.insert(fr, l[i], options={'FAST'})
            fc.update()

act.use_frame_range = True
act.frame_start = 1
act.frame_end = 1 + N
act['speed_mps'] = float(SPEED)
sc = bpy.context.scene
sc.render.fps = FPS
sc.frame_start = 1
sc.frame_end = 1 + N

# ----------------------------------------------------------------------------- verify the FK model against Blender
for chk in (1, 7, 14):
    sc.frame_set(chk)
    P = pose_all(frames_bases[chk - 1])
    dmax = 0.0
    for nm in ('toe_front.L', 'toe_mid.R', 'toe_back.L', 'head', 'abdomen_4', 'antenna_6.L'):
        pb = rig.pose.bones[nm]
        a = pb.matrix @ Vector((0, LENGTH[nm], 0))
        b = P[nm] @ Vector((0, LENGTH[nm], 0))
        dmax = max(dmax, (a - b).length)
    print("FK check frame %d: max tail diff %.2e" % (chk, dmax))
sc.frame_set(1)
print("walk action created: frames %d..%d, speed_mps=%.3f" % (act.frame_start, act.frame_end, act['speed_mps']))
