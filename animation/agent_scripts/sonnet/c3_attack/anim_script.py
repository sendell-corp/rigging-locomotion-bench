"""Centaur 'attack' action: wind-up, overhead chop with the right arm + stomp, recovery.

Run:  blender -b rig.blend -P anim_script.py
Hooves stay planted except the right fore hoof, which is lifted in the wind-up and
stomped back on the exact same spot at the hit (planar 2-link IK, baked).  The human
torso, arms, head and tail carry the strike.  Motion is authored as euler deltas about
armature axes (applied in the parent's posed frame), sampled on every frame and baked
to pose-bone quaternion keyframes.
"""
import math
import bpy
from mathutils import Euler

N = 60                      # frames in the loop; frame_end = 1 + N
F0, F1 = 1, 1 + N
R = (0.0, 0.0, 0.0)
K_FAST = 1.1                # speed at the hit relative to the segment's average speed
K_STOMP = 0.2              # hoof touch-down speed relative to its average descent speed

T_MID, T_WIND, T_COCK, T_HIT, T_FOLLOW, T_SETTLE, T_REST = 10, 19, 21, 29, 32, 38, 55

# ---------------------------------------------------------------------------
# key tables: bone -> [(frame, (rx, ry, rz) degrees, mode)]
#   h: ease in/out   a: auto (Catmull-Rom)   f: ease-in, keeps speed    c: ease-in, stops
# ---------------------------------------------------------------------------
K = {}


def key(bone, mid, wind, cock, hit, settle):
    follow = tuple(h + 0.2 * (h - c) for h, c in zip(hit, cock))
    settle = tuple(0.9 * f for f in follow)      # impact pose held, then a monotone return to rest
    K[bone] = [(F0, R, 'h'), (T_MID, mid, 'a'), (T_WIND, wind, 'h'), (T_COCK, cock, 'h'),
               (T_HIT, hit, 'f'), (T_FOLLOW, follow, 'h'), (T_SETTLE, settle, 'h'),
               (T_REST, R, 'h'), (F1, R, 'h')]


# human torso: lean back + twist right, then lunge forward + twist left
key('torso1', (-3, 0, -3), (-9, 0, -9), (-10, 0, -10), (13, 0, 10), (12, 0, 8))
key('torso2', (-3, 0, -4), (-9, 0, -11), (-10, 0, -12), (13, 0, 12), (12, 0, 9))
key('torso3', (-2, 0, -3), (-6, 0, -10), (-7, 0, -11), (10, 0, 8), (9, 0, 7))
# neck / head keep the gaze on the target
key('neck1', (2, 0, 2), (6, 0, 5), (6, 0, 5), (3, 0, -5), (3, 0, -4))
key('neck2', (2, 0, 2), (7, 0, 4), (7, 0, 4), (3, 0, -4), (3, 0, -3))
key('head', (2, 0, 1), (8, 0, 3), (8, 0, 3), (4, 0, -3), (4, 0, -2))
# striking arm (right)
key('clavicle.R', (0, 4, 0), (0, 12, 0), (0, 13, 0), (0, 2, 0), (0, 2, 0))
key('arm_upper.R', (-100, -5, 0), (-190, -18, 0), (-195, -20, 0), (-96, 5, 0), (-80, 5, 0))
key('arm_lower.R', (-30, 0, 0), (-75, 0, 0), (-85, 0, 0), (-8, 0, 0), (-20, 0, 0))
key('hand.R', (-5, 0, 0), (-15, 0, 0), (-20, 0, 0), (5, 0, 0), (0, 0, 0))
# off arm (left): guard in front of the chest, swings back as the right comes down
key('clavicle.L', R, (0, -8, 0), (0, -8, 0), R, R)
key('arm_upper.L', (-15, -12, 0), (-35, -20, 0), (-37, -21, 0), (15, -12, 0), (8, -8, 0))
key('arm_lower.L', (-20, 0, 0), (-70, 0, 0), (-72, 0, 0), (-25, 0, 0), (-30, 0, 0))
# tail: lifts in the wind-up, whips down on the hit (each segment lags the one before)
for i, amp in enumerate((1.0, 0.9, 0.8, 0.7), start=1):
    key('tail%d' % i, (4 * amp, 0, -2 * amp), (10 * amp, 0, -6 * amp), (11 * amp, 0, -6 * amp),
        (-12 * amp, 0, 6 * amp), (-3 * amp, 0, 2 * amp))

DELAY = {'arm_upper.L': 1, 'arm_lower.L': 1, 'clavicle.L': 1, 'head': 1, 'neck2': 1,
         'tail1': 1, 'tail2': 2, 'tail3': 3, 'tail4': 4}

# right fore hoof lift height (m): up during the wind-up, stomped down exactly at the hit
LIFT = 0.17
HKEYS = [(F0, (0, 0, 0), 'h'), (8, (0, 0, 0), 'h'), (18, (LIFT, 0, 0), 'h'), (T_COCK, (LIFT, 0, 0), 'h'),
         (T_HIT, (0, 0, 0), 'c'), (F1, (0, 0, 0), 'h')]


# ---------------------------------------------------------------------------
def build_channel(keys):
    fr = [k[0] for k in keys]
    vl = [k[1] for k in keys]
    md = [k[2] for k in keys]
    tin, tout = [], []
    for i in range(len(keys)):
        a = b = 0.0
        if md[i] in ('f', 'c') and i > 0:
            a = (K_FAST if md[i] == 'f' else K_STOMP) * (vl[i] - vl[i - 1]) / (fr[i] - fr[i - 1])
            b = a if md[i] == 'f' else 0.0
        elif md[i] == 'a' and 0 < i < len(keys) - 1:
            a = b = (vl[i + 1] - vl[i - 1]) / (fr[i + 1] - fr[i - 1])
        tin.append(a)
        tout.append(b)

    def ev(t):
        if t <= fr[0]:
            return vl[0]
        if t >= fr[-1]:
            return vl[-1]
        j = 0
        while fr[j + 1] < t:
            j += 1
        dt = fr[j + 1] - fr[j]
        u = (t - fr[j]) / dt
        h00 = 2 * u ** 3 - 3 * u ** 2 + 1
        h10 = u ** 3 - 2 * u ** 2 + u
        h01 = -2 * u ** 3 + 3 * u ** 2
        h11 = u ** 3 - u ** 2
        return h00 * vl[j] + h10 * tout[j] * dt + h01 * vl[j + 1] + h11 * tin[j + 1] * dt
    return ev


rig = bpy.data.objects['rig']
scene = bpy.context.scene
scene.render.fps = 24
scene.frame_start, scene.frame_end = F0, F1

# --- planar 2-link IK for the right fore leg (upper | lower+cannon rigid), keeps the hoof's y,x fixed
bn = rig.data.bones
P0 = bn['fore_upper.R'].head_local
P1 = bn['fore_lower.R'].head_local
FT = bn['fore_cannon.R'].tail_local            # hoof pivot
v1 = complex(P1.y - P0.y, P1.z - P0.z)
v2 = complex(FT.y - P1.y, FT.z - P1.z)
L1, L2 = abs(v1), abs(v2)
SLACK = (L1 + L2) - abs(v1 + v2)


def foreleg_ik(h):
    """-> (upper_rx, lower_rx, hoof_rx) in degrees for a hoof lifted straight up by h metres."""
    if h <= 1e-6:
        return (0.0, 0.0, 0.0)
    d = (v1 + v2) + complex(0.0, h)
    D = abs(d) + SLACK
    c = max(-1.0, min(1.0, (D * D - L1 * L1 - L2 * L2) / (2 * L1 * L2)))
    th2 = math.acos(c)                         # knee flexes back (positive about +X)
    e2 = complex(math.cos(th2), math.sin(th2))
    w = v1 + e2 * v2
    th1 = math.atan2(d.imag, d.real) - math.atan2(w.imag, w.real)
    return (math.degrees(th1), math.degrees(th2), -math.degrees(th1 + th2))


CH ={name: [build_channel([(k[0], k[1][a], k[2]) for k in keys]) for a in range(3)] for name, keys in K.items()}


def euler_deg(name, t):
    if name in CH:
        return tuple(c(t) for c in CH[name])
    ik = foreleg_ik(max(0.0, hch(t)[0]))
    idx = {'fore_upper.R': 0, 'fore_lower.R': 1, 'fore_hoof.R': 2}[name]
    return (ik[idx], 0.0, 0.0)


ANIMATED = list(CH.keys()) + ['fore_upper.R', 'fore_lower.R', 'fore_hoof.R']

_h0 = build_channel([(k[0], k[1][0], k[2]) for k in HKEYS])


def hch(t):
    return (_h0(t),)

if rig.animation_data is None:
    rig.animation_data_create()
old = bpy.data.actions.get('attack')
if old is not None:
    bpy.data.actions.remove(old)
act = bpy.data.actions.new('attack')
rig.animation_data.action = act

frames = list(range(F0, F1 + 1))
for name in ANIMATED:
    pb = rig.pose.bones[name]
    pb.rotation_mode = 'QUATERNION'
    rest3 = pb.bone.matrix_local.to_3x3()
    rest_inv = rest3.inverted()
    delay = DELAY.get(name, 0)
    qs, prev = [], None
    for f in frames:
        e = Euler([math.radians(a) for a in euler_deg(name, f - delay)], 'XYZ')
        q = (rest_inv @ e.to_matrix() @ rest3).to_quaternion()
        if prev is not None and q.dot(prev) < 0:
            q.negate()
        prev = q
        qs.append(q)
    for ai in range(4):
        fc = act.fcurves.new('pose.bones["%s"].rotation_quaternion' % name, index=ai, action_group=name)
        fc.keyframe_points.add(len(frames))
        for kp, f, q in zip(fc.keyframe_points, frames, qs):
            kp.co = (f, q[ai])
            kp.interpolation = 'LINEAR'
        fc.update()

act.use_frame_range = True
act.frame_start = F0
act.frame_end = F1
act['speed_mps'] = 0.0
rig.animation_data.action = act
