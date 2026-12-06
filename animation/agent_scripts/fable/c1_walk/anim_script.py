# anim_script.py -- hexapod "walk" cycle (alternating tripods), in place, baked to pose-bone keyframes.
# Run:  blender -b rig.blend -P anim_script.py
# The whole pose is computed analytically (own FK/IK in pure Python) and written straight into
# keyframes, so there are no constraints/helpers left to bake.
import math

# ----------------------------------------------------------------------------- parameters
N = 28                 # frames per cycle (frame 1+N == frame 1)
FPS = 24.0
STRIDE = 0.50          # metres travelled per cycle
SPEED = STRIDE / (N / FPS)
DUTY = 0.60            # fraction of the cycle each foot is on the ground
LIFT = 0.125           # swing height of the foot tip
FLAT = 0.13            # fraction of the swing (each end) with no horizontal world motion
DROP = 0.050           # body carried a bit lower than rest (bends the knees)
COXA_K = 0.5           # share of the fore-aft reach done by coxa yaw
FOOT_SWING = math.radians(16.0)   # tarsus trails, then reaches, while the foot is in the air
EXT_MAX = 0.915        # stance centres are chosen so legs stay below this share of femur+tibia length

LEGS = {  # name: (side, position, tripod phase offset)
    "L1": ("L", "front", 0.0), "R2": ("R", "mid", 0.0), "L3": ("L", "back", 0.0),
    "R1": ("R", "front", 0.5), "L2": ("L", "mid", 0.5), "R3": ("R", "back", 0.5),
}
SEGS = ("coxa", "femur", "tibia", "tarsus", "foot", "toe")
MID = DUTY / 2.0       # mid-stance phase of tripod A


# ----------------------------------------------------------------------------- tiny linear algebra
def vadd(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def vsub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def vmul(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def vdot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def vcross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def vlen(a): return math.sqrt(vdot(a, a))
def vnorm(a):
    l = vlen(a)
    return (a[0] / l, a[1] / l, a[2] / l) if l > 1e-12 else (0.0, 0.0, 1.0)

I3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
def mmul(A, B):
    return tuple(tuple(A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j] for j in range(3)) for i in range(3))
def mT(A): return tuple(tuple(A[j][i] for j in range(3)) for i in range(3))
def mvec(A, v): return (vdot(A[0], v), vdot(A[1], v), vdot(A[2], v))
def clamp(x, lo, hi): return lo if x < lo else hi if x > hi else x

def axis_angle(axis, ang):
    x, y, z = vnorm(axis)
    c, s = math.cos(ang), math.sin(ang)
    t = 1.0 - c
    return ((t * x * x + c, t * x * y - s * z, t * x * z + s * y),
            (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
            (t * x * z - s * y, t * y * z + s * x, t * z * z + c))

AX, AY, AZ = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)
def rx(a): return axis_angle(AX, a)
def ry(a): return axis_angle(AY, a)
def rz(a): return axis_angle(AZ, a)

def from_to(a, b):
    """shortest-arc rotation taking unit vector a onto unit vector b"""
    v = vcross(a, b)
    s = vlen(v)
    c = vdot(a, b)
    if s < 1e-10:
        return I3
    return axis_angle(v, math.atan2(s, c))

def m2q(M):
    """3x3 rotation -> quaternion (w, x, y, z)"""
    tr = M[0][0] + M[1][1] + M[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = (0.25 * s, (M[2][1] - M[1][2]) / s, (M[0][2] - M[2][0]) / s, (M[1][0] - M[0][1]) / s)
    elif M[0][0] > M[1][1] and M[0][0] > M[2][2]:
        s = math.sqrt(1.0 + M[0][0] - M[1][1] - M[2][2]) * 2.0
        q = ((M[2][1] - M[1][2]) / s, 0.25 * s, (M[0][1] + M[1][0]) / s, (M[0][2] + M[2][0]) / s)
    elif M[1][1] > M[2][2]:
        s = math.sqrt(1.0 + M[1][1] - M[0][0] - M[2][2]) * 2.0
        q = ((M[0][2] - M[2][0]) / s, (M[0][1] + M[1][0]) / s, 0.25 * s, (M[1][2] + M[2][1]) / s)
    else:
        s = math.sqrt(1.0 + M[2][2] - M[0][0] - M[1][1]) * 2.0
        q = ((M[1][0] - M[0][1]) / s, (M[0][2] + M[2][0]) / s, (M[1][2] + M[2][1]) / s, 0.25 * s)
    l = math.sqrt(sum(c * c for c in q))
    q = tuple(c / l for c in q)
    return q if q[0] >= 0.0 else tuple(-c for c in q)

def smooth(x):
    x = clamp(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)

def wrap(a):
    while a > math.pi: a -= 2.0 * math.pi
    while a < -math.pi: a += 2.0 * math.pi
    return a

D2R = math.pi / 180.0
TAU = 2.0 * math.pi


# ----------------------------------------------------------------------------- pose solver
class Solver:
    """bones: name -> dict(parent, R (3x3 rest, armature space, columns = bone axes), h (head), t (tail))"""

    def __init__(self, bones):
        self.bones = bones
        self.centre = dict((k, 0.0) for k in LEGS)   # fore-aft shift of each foot's stance centre

    # -- FK helpers
    def pre(self, name):
        b = self.bones[name]
        p = b["parent"]
        if p is None:
            return b["R"], b["h"]
        bp = self.bones[p]
        M = mmul(self.poseR[p], mT(bp["R"]))
        return mmul(M, b["R"]), vadd(self.poseH[p], mvec(M, vsub(b["h"], bp["h"])))

    def place(self, name, basis, loc=None):
        preR, h = self.pre(name)
        if loc is not None:
            h = vadd(h, mvec(preR, loc))
        self.poseR[name] = mmul(preR, basis)
        self.poseH[name] = h
        self.basis[name] = basis

    def delta(self, name, Rd):
        """rotate the bone by Rd expressed along armature axes (in the frame carried by its parent)"""
        R = self.bones[name]["R"]
        self.place(name, mmul(mT(R), mmul(Rd, R)))

    # -- foot trajectory (armature space, relative to the rest position of the foot tip)
    def foot(self, p):
        """p = leg phase in [0,1).  returns (dy, dz, foot pitch)"""
        half = 0.5 * DUTY * STRIDE
        if p < DUTY:
            return -half + STRIDE * p, 0.0, 0.0
        s = (p - DUTY) / (1.0 - DUTY)
        g = smooth((s - FLAT) / (1.0 - 2.0 * FLAT))
        dy = half + STRIDE * (p - DUTY) - STRIDE * g
        dz = LIFT * math.sin(math.pi * s)
        pitch = FOOT_SWING * 1.3 * math.sin(TAU * s) * math.sin(math.pi * s)
        return dy, dz, pitch

    def leg(self, key, phi):
        side, pos, off = LEGS[key]
        coxa, femur, tibia, tarsus, foot, toe = ["%s_%s.%s" % (s, pos, side) for s in SEGS]
        B = self.bones
        dy, dz, pitch = self.foot((phi + off) % 1.0)
        Rfoot = rx(pitch)
        tip = vadd(B[toe]["t"], (0.0, dy + self.centre[key], dz))
        T = vadd(tip, mvec(Rfoot, vsub(B[tarsus]["h"], B[toe]["t"])))      # ankle target

        # coxa: yaw about the vertical so the leg plane follows the foot
        self.place(coxa, I3); self.place(femur, I3); self.place(tibia, I3)
        H = self.poseH[coxa]
        A0 = self.pre(tarsus)[1]
        psi = wrap(math.atan2(T[1] - H[1], T[0] - H[0]) - math.atan2(A0[1] - H[1], A0[0] - H[0])) * COXA_K
        psi = clamp(psi, -0.6, 0.6)
        preC = self.pre(coxa)[0]
        self.place(coxa, mmul(mT(preC), mmul(rz(psi), preC)))

        # femur + tibia: two-bone IK (knee hinge, then shortest-arc aim of the femur)
        self.place(femur, I3); self.place(tibia, I3)
        F = self.poseH[femur]
        K0 = self.poseH[tibia]
        Rt0 = self.poseR[tibia]
        A0 = self.pre(tarsus)[1]
        a = vsub(K0, F); b = vsub(A0, K0)
        l1 = vlen(a); l2 = vlen(b)
        tv = vsub(T, F)
        d = vlen(tv)
        ext = d / (l1 + l2)
        dc = clamp(d, abs(l1 - l2) * 1.02 + 1e-4, (l1 + l2) * 0.999)
        ang = math.acos(clamp((dc * dc - l1 * l1 - l2 * l2) / (2.0 * l1 * l2), -1.0, 1.0))
        ang0 = math.acos(clamp(vdot(a, b) / (l1 * l2), -1.0, 1.0))
        Rk = axis_angle(vcross(a, b), ang - ang0)
        A1 = vadd(K0, mvec(Rk, b))
        Qf = from_to(vnorm(vsub(A1, F)), vnorm(tv))
        preF = self.pre(femur)[0]
        self.place(femur, mmul(mT(preF), mmul(Qf, preF)))
        preT = self.pre(tibia)[0]
        self.place(tibia, mmul(mT(preT), mmul(Qf, mmul(Rk, Rt0))))

        # tarsus: keeps a prescribed armature-space orientation (flat/planted during stance)
        preS = self.pre(tarsus)[0]
        self.place(tarsus, mmul(mT(preS), mmul(Rfoot, B[tarsus]["R"])))
        self.place(foot, I3); self.place(toe, I3)
        self.ext[key] = ext

    # -- whole pose at cycle phase phi
    def solve(self, phi):
        self.poseR = {}; self.poseH = {}; self.basis = {}; self.ext = {}
        B = self.bones
        c1 = math.cos(TAU * (phi - MID))        # once per cycle, +1 at mid-stance of tripod A (L1 R2 L3)
        s1 = math.sin(TAU * (phi - MID))
        c2 = math.cos(2 * TAU * (phi - MID))    # twice per cycle, +1 at each mid-stance
        s2 = math.sin(2 * TAU * (phi - MID))

        # --- body (root): bob, weight shift toward the supporting tripod, small roll / yaw / pitch
        dz = -DROP + 0.011 * c2
        dx = 0.017 * c1
        dy = 0.003 * s2
        yaw = -2.0 * D2R * c1
        roll = 1.6 * D2R * math.cos(TAU * (phi - MID - 0.04))
        pitch = 0.8 * D2R * s2
        Rb = mmul(rz(yaw), mmul(ry(roll), rx(pitch)))
        R0 = B["thorax"]["R"]
        self.place("thorax", mmul(mT(R0), mmul(Rb, R0)), mvec(mT(R0), (dx, dy, dz)))

        # --- front: prothorax / neck / head keep the gaze steady, small nod
        self.delta("prothorax", mmul(rz(-0.30 * yaw), rx(0.3 * D2R * math.sin(2 * TAU * (phi - MID - 0.05)))))
        self.delta("neck", mmul(rz(-0.35 * yaw), mmul(ry(-0.4 * roll), rx(0.9 * D2R * math.sin(2 * TAU * (phi - MID - 0.10))))))
        self.delta("head", mmul(rz(-0.30 * yaw), mmul(ry(-0.4 * roll), rx(1.3 * D2R * math.sin(2 * TAU * (phi - MID - 0.16))))))
        for side, ph in (("L", 0.0), ("R", 0.13)):
            for i in range(1, 7):
                fore = (0.9 + 0.55 * i) * D2R * math.sin(2 * TAU * (phi - MID - 0.20 - 0.045 * i - ph))
                lat = (0.6 + 0.40 * i) * D2R * math.sin(TAU * (phi - MID - 0.10 - 0.06 * i - ph))
                self.delta("antenna_%d.%s" % (i, side), mmul(rx(fore), ry(lat)))
            sg = -1.0 if side == "L" else 1.0
            self.delta("mandible_1.%s" % side, ry(sg * (2.5 + 2.5 * math.sin(2 * TAU * (phi - 0.07 - ph))) * D2R))
            self.delta("mandible_2.%s" % side, ry(sg * (1.5 + 1.5 * math.sin(2 * TAU * (phi - 0.15 - ph))) * D2R))

        # --- rear: metathorax + abdomen follow through (wag once per cycle, bounce twice)
        chain = ("metathorax", "abdomen_1", "abdomen_2", "abdomen_3", "abdomen_4")
        wag = (0.7, 1.7, 2.3, 2.8, 3.2)
        bounce = (0.3, 0.8, 1.1, 1.3, 1.5)
        for i, name in enumerate(chain):
            w = wag[i] * D2R * math.cos(TAU * (phi - MID - 0.10 - 0.07 * i))
            u = -bounce[i] * D2R * math.cos(2 * TAU * (phi - MID - 0.08 - 0.05 * i))
            self.delta(name, mmul(rz(w), rx(u)))

        # --- legs
        for key in LEGS:
            self.leg(key, phi)

        # anything left keeps its rest pose
        for name in B:
            if name not in self.basis:
                self.place_chain(name)
        loc = mvec(mT(R0), (dx, dy, dz))
        return dict(self.basis), loc

    def place_chain(self, name):
        p = self.bones[name]["parent"]
        if p is not None and p not in self.basis:
            self.place_chain(p)
        self.place(name, I3)

    def tune_centres(self):
        """shift each foot's stance centre fore/aft so that the leg stays as far from full extension as possible"""
        cands = [-0.16 + 0.02 * i for i in range(17)]
        worst = dict((k, []) for k in LEGS)
        for c in cands:
            for k in LEGS:
                self.centre[k] = c
            mx = dict((k, 0.0) for k in LEGS)
            for f in range(N):
                self.solve(f / float(N))
                for k in LEGS:
                    mx[k] = max(mx[k], self.ext[k])
            for k in LEGS:
                worst[k].append(mx[k])
        for k in LEGS:
            ok = [i for i in range(len(cands)) if worst[k][i] <= EXT_MAX]
            if ok:
                best = min(ok, key=lambda i: abs(cands[i]))
            else:
                best = min(range(len(cands)), key=lambda i: worst[k][i])
            self.centre[k] = cands[best]
        return worst


def build(bones):
    """returns (frames, solver); frames[i] for frame 1+i, i = 0..N : (dict bone -> quaternion, root location)"""
    sv = Solver(bones)
    sv.tune_centres()
    frames = []
    prev = {}
    for i in range(N):
        basis, loc = sv.solve(i / float(N))
        quats = {}
        for name, M in basis.items():
            q = m2q(M)
            if name in prev and sum(x * y for x, y in zip(q, prev[name])) < 0.0:
                q = tuple(-x for x in q)
            quats[name] = q
        prev = quats
        frames.append((quats, loc))
    frames.append((dict(frames[0][0]), frames[0][1]))      # frame 1+N == frame 1 exactly
    return frames, sv


# ----------------------------------------------------------------------------- Blender side
def main_blender(bpy):
    rig = bpy.data.objects["rig"]
    bones = {}
    for b in rig.data.bones:
        m = b.matrix_local
        bones[b.name] = {
            "parent": b.parent.name if b.parent else None,
            "R": tuple(tuple(float(m[i][j]) for j in range(3)) for i in range(3)),
            "h": tuple(float(c) for c in b.head_local),
            "t": tuple(float(c) for c in b.tail_local),
        }
    frames, sv = build(bones)

    scene = bpy.context.scene
    scene.render.fps = 24
    scene.render.fps_base = 1.0
    scene.frame_start = 1
    scene.frame_end = N

    old = bpy.data.actions.get("walk")
    if old is not None:
        bpy.data.actions.remove(old)
    act = bpy.data.actions.new("walk")
    act.name = "walk"
    act.use_fake_user = True

    def curve(path, index, group, values):
        fc = act.fcurves.new(data_path=path, index=index, action_group=group)
        fc.keyframe_points.add(len(values))
        for k, v in enumerate(values):
            kp = fc.keyframe_points[k]
            kp.co = (1.0 + k, v)
            kp.interpolation = 'LINEAR'
        fc.update()

    root = "thorax"
    for name in bones:
        pb = rig.pose.bones[name]
        pb.rotation_mode = 'QUATERNION'
        path = 'pose.bones["%s"].rotation_quaternion' % name
        for c in range(4):
            curve(path, c, name, [fr[0][name][c] for fr in frames])
    for c in range(3):
        curve('pose.bones["%s"].location' % root, c, root, [fr[1][c] for fr in frames])

    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    act["speed_mps"] = float(SPEED)

    if rig.animation_data is None:
        rig.animation_data_create()
    rig.animation_data.action = act
    scene.frame_set(1)
    print("anim_script: action '%s' frames 1..%d  speed_mps=%.4f  stance centres=%s"
          % (act.name, 1 + N, SPEED, dict((k, round(v, 2)) for k, v in sv.centre.items())))


try:
    import bpy
except ImportError:
    bpy = None

if bpy is not None:
    main_blender(bpy)
