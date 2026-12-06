"""Gorilla double-fist slam ("attack"), baked to pose-bone keyframes on armature `rig`.

The pose is solved analytically (world-space rotations, two-bone IK for legs and arms) and baked
frame by frame, so no constraints/drivers remain. Feet stay planted for the whole clip.
"""
import math
import bpy
from mathutils import Vector, Matrix, Quaternion

DIAG = False

ACTION_NAME = "attack"
F_START = 1
F_DIP = 6       # end of the small forward dip / squat
F_APEX = 24     # arms fully raised, chest reared up; the strike starts here
F_HIT = 30      # fists hit the ground
F_SETTLE = 33   # end of the impact hold, recovery starts
F_END = 47      # == frame 1 pose (loop)

rig = bpy.data.objects["rig"]
BONES = rig.data.bones
REST = {b.name: b.matrix_local.copy() for b in BONES}
RINV = {k: v.inverted() for k, v in REST.items()}
PAR = {b.name: (b.parent.name if b.parent else None) for b in BONES}
LEN = {b.name: b.length for b in BONES}
ORDER = [b.name for b in BONES]


# ---------------------------------------------------------------- easing / tracks
def clamp01(u):
    return max(0.0, min(1.0, u))


def e_lin(u):
    return u


def e_io(u):
    return u * u * u * (u * (6.0 * u - 15.0) + 10.0)


def e_in(u):
    return u ** 1.5


def e_out(u):
    return 1.0 - (1.0 - u) ** 2.0


EASE = {"lin": e_lin, "io": e_io, "in": e_in, "out": e_out}


def track(keys, f):
    """keys: [(frame, value, ease_of_segment_ending_here)]"""
    if f <= keys[0][0]:
        return keys[0][1]
    for (f0, v0, _), (f1, v1, ez) in zip(keys, keys[1:]):
        if f <= f1:
            u = clamp01((f - f0) / float(f1 - f0))
            return v0 + (v1 - v0) * EASE[ez](u)
    return keys[-1][1]


# total torso pitch (deg, negative = chest up/back, positive = chest down/forward)
K_T = [(F_START, 0.0, "lin"), (F_DIP, 4.0, "io"), (F_APEX, -18.0, "io"),
       (F_HIT, 8.0, "in"), (F_SETTLE, 6.0, "out"), (F_END, 0.0, "io")]
# pelvis drop (m)
K_DZ = [(F_START, -0.09, "lin"), (F_DIP, -0.10, "io"), (F_APEX, -0.08, "io"),
        (F_HIT, -0.105, "in"), (F_SETTLE, -0.095, "out"), (F_END, -0.09, "io")]
# shoulder shrug (deg, positive raises the shoulders)
K_SH = [(F_START, 0.0, "lin"), (F_DIP, 0.0, "lin"), (F_APEX, 6.0, "io"),
        (F_HIT, -3.0, "in"), (F_SETTLE, -2.0, "out"), (F_END, 0.0, "io")]


# ---------------------------------------------------------------- pose solver
class Pose:
    def __init__(self):
        self.P = {}
        self.B = {}

    def inherited(self, n):
        p = PAR[n]
        if p is None:
            return REST[n].copy()
        return self.P[p] @ RINV[p] @ REST[n]

    def head(self, n):
        return self.inherited(n).translation

    def direction(self, n):
        return (self.inherited(n).to_3x3() @ Vector((0.0, 1.0, 0.0))).normalized()

    def set_matrix(self, n, M):
        self.P[n] = M
        self.B[n] = self.inherited(n).inverted() @ M

    def rot(self, n, q, offset=None):
        """world-space rotation about the head of the inherited bone (+ optional world offset)"""
        inh = self.inherited(n)
        h = inh.translation
        o = offset if offset is not None else Vector()
        M = Matrix.Translation(h + o) @ q.to_matrix().to_4x4() @ Matrix.Translation(-h) @ inh
        self.set_matrix(n, M)

    def orient(self, n, d_new, s_new, s_rest):
        """world orientation from bone direction + bend-plane side vector (no roll drift)"""
        r3 = REST[n].to_3x3()
        d_rest = r3 @ Vector((0.0, 1.0, 0.0))
        R = frame3(d_new, s_new) @ frame3(d_rest, s_rest).inverted() @ r3
        self.set_matrix(n, Matrix.Translation(self.head(n)) @ R.to_4x4())

    def aim(self, n, new_dir):
        cur = self.direction(n)
        self.rot(n, cur.rotation_difference(new_dir.normalized()))


def frame3(d, s):
    y = d.normalized()
    x = s - y * s.dot(y)
    x.normalize()
    z = x.cross(y)
    return Matrix(((x.x, y.x, z.x), (x.y, y.y, z.y), (x.z, y.z, z.z)))


def rx(a):
    return Quaternion((1.0, 0.0, 0.0), a)


def ry(a):
    return Quaternion((0.0, 1.0, 0.0), a)


def ik2(H, T, a, b, pole):
    v = T - H
    d = v.length
    dirv = v / d
    dmax = (a + b) * 0.9999
    dmin = abs(a - b) * 1.0001 + 1e-4
    dc = min(max(d, dmin), dmax)
    cosA = max(-1.0, min(1.0, (a * a + dc * dc - b * b) / (2.0 * a * dc)))
    ang = math.acos(cosA)
    pp = pole - dirv * pole.dot(dirv)
    pp.normalize()
    K = H + dirv * (a * cosA) + pp * (a * math.sin(ang))
    return K, H + dirv * dc, max(0.0, d - dmax), pp


PIVOT = Vector((0.0, 0.49, 1.04))   # hips
W0 = {s: REST["hand." + s].translation.copy() for s in "LR"}
B_UP = math.radians(62.0)    # raised fists: forward-up (angle from vertical)
R_UP = 0.80                  # shoulder-to-wrist distance when raised
G_FWD = {"L": 0.30, "R": 0.30}       # how far in front of the rest knuckles the fists land
ARM_POLE = {"L": Vector((0.6, 0.8, 0.0)), "R": Vector((-0.6, 0.8, 0.0))}
PP_REST = {}
for _s in "LR":
    _ax = (W0[_s] - REST["upper_arm." + _s].translation).normalized()
    _pp = ARM_POLE[_s] - _ax * ARM_POLE[_s].dot(_ax)
    PP_REST[_s] = _pp.normalized()
REACH_ERR = [0.0, 0.0]   # worst leg / arm overreach (m)


def sag_point(side, S, beta, rad, widen=0.0):
    """wrist position on a sagittal arc around the shoulder; x stays at the rest value so that
    the web between the two hands (weighted to both hands) is never stretched sideways"""
    sx = 1.0 if side == "L" else -1.0
    return Vector((W0[side].x + sx * widen, S.y - rad * math.sin(beta), S.z + rad * math.cos(beta)))


def wrist_target(side, sx, f, S):
    """returns (wrist target in armature space, hand-plant weight)"""
    w0 = W0[side]
    g = w0 + Vector((0.0, -G_FWD[side], 0.0))
    r0v = w0 - S
    b0 = math.atan2(-r0v.y, r0v.z)                   # rest: arm hanging, slightly forward
    r0 = math.hypot(r0v.y, r0v.z)
    if f <= F_DIP:
        return w0.copy(), 1.0
    if f <= F_APEX:
        # lift off the ground first, then raise both fists forward and up
        t = (f - F_DIP) / float(F_APEX - F_DIP)
        e = e_io(t)
        beta = b0 + (B_UP - b0) * e
        rad = r0 + (R_UP - r0) * e - 0.22 * math.sin(math.pi * e)
        tgt = sag_point(side, S, beta, rad, 0.04 * math.sin(math.pi * e))
        tgt.z += 0.20 * math.sin(math.pi * e_io(clamp01(t / 0.45)))
        wp = 1.0 - e_io(clamp01((f - F_DIP - 3) / 6.0))
        return tgt, wp
    if f <= F_HIT:
        # the strike: both fists sweep down and forward onto the ground
        e = e_in((f - F_APEX) / float(F_HIT - F_APEX))
        b = g - S
        b1 = math.atan2(-b.y, b.z)
        r1 = math.hypot(b.y, b.z)
        beta = B_UP + (b1 - B_UP) * e
        rad = R_UP + (r1 - R_UP) * e - 0.15 * math.sin(math.pi * e)
        wp = e_io(clamp01((f - F_APEX - 2) / float(F_HIT - F_APEX - 2)))
        return sag_point(side, S, beta, rad, 0.04 * math.sin(math.pi * e)), wp
    if f <= F_SETTLE:
        return g.copy(), 1.0
    # recovery: lift the paws clear of the ground, carry them back, set them down
    u = (f - F_SETTLE) / float(F_END - F_SETTLE)
    lift = 0.26 * math.sin(math.pi * u) ** 0.8
    return g.lerp(w0, e_io(u)) + Vector((0.0, 0.0, lift)), 1.0


def pose_at(f):
    S = Pose()
    T = track(K_T, f)
    dz = track(K_DZ, f)
    sh = track(K_SH, f)
    ph = math.radians(T)

    # pelvis: pitch about the hips, drop (hips slide back a little as the knees fold)
    off = Vector((0.0, -0.3 * dz, dz))
    M = (Matrix.Translation(PIVOT + off) @ rx(ph * 0.30).to_matrix().to_4x4()
         @ Matrix.Translation(-PIVOT) @ REST["root"])
    S.set_matrix("root", M)
    for n, fr in (("spine_1", 0.20), ("spine_2", 0.20), ("spine_3", 0.18), ("spine_4", 0.12)):
        S.rot(n, rx(ph * fr))
    counter = math.radians(0.25 * T) - ph          # keep the head looking roughly forward
    S.rot("neck", rx(counter * 0.5))
    S.rot("head", rx(counter * 0.5))

    # legs: feet stay exactly where they are in the rest pose
    for side in "LR":
        th, sn, ft, to = "thigh." + side, "shin." + side, "foot." + side, "toe." + side
        A = REST[ft].translation
        Hh = S.head(th)
        Kn, end, err, _ = ik2(Hh, A, LEN[th], LEN[sn], Vector((0.0, -1.0, 0.0)))
        REACH_ERR[0] = max(REACH_ERR[0], err)
        S.aim(th, Kn - Hh)
        S.aim(sn, end - S.head(sn))
        S.set_matrix(ft, REST[ft].copy())
        S.set_matrix(to, REST[to].copy())

    # arms
    for side, sx in (("L", 1.0), ("R", -1.0)):
        cl, ua, fa, ha, fi = ("clavicle." + side, "upper_arm." + side, "forearm." + side,
                              "hand." + side, "fingers." + side)
        S.rot(cl, ry(-sx * math.radians(sh)))
        Sh = S.head(ua)
        tgt, wp = wrist_target(side, sx, f, Sh)
        # elbow bend side: the rest side vector carried along with the shoulder swing (no extra twist)
        inh_ua = S.inherited(ua)
        r3 = REST[ua].to_3x3().inverted()
        ax_rest = (W0[side] - REST[ua].translation).normalized()
        pp_inh = inh_ua.to_3x3() @ (r3 @ PP_REST[side])
        ax_inh = inh_ua.to_3x3() @ (r3 @ ax_rest)
        pole = ax_inh.rotation_difference((tgt - Sh).normalized()) @ pp_inh
        El, end, err, pp = ik2(Sh, tgt, LEN[ua], LEN[fa], pole)
        REACH_ERR[1] = max(REACH_ERR[1], err)
        S.aim(ua, El - Sh)
        S.aim(fa, end - S.head(fa))
        fa_d = (S.P[fa].to_3x3() @ Vector((0.0, 1.0, 0.0))).normalized()
        fa_r = (REST[fa].to_3x3() @ Vector((0.0, 1.0, 0.0))).normalized()
        psi = math.atan2(fa_r.y * fa_d.z - fa_r.z * fa_d.y, fa_r.y * fa_d.y + fa_r.z * fa_d.z)
        Rh = rx(psi * (1.0 - wp)).to_matrix() @ REST[ha].to_3x3()
        S.set_matrix(ha, Matrix.Translation(S.head(ha)) @ Rh.to_4x4())
        S.set_matrix(fi, S.inherited(fi))
    return S


# ---------------------------------------------------------------- bake
def build():
    old = bpy.data.actions.get(ACTION_NAME)
    if old is not None:
        bpy.data.actions.remove(old)
    act = bpy.data.actions.new(ACTION_NAME)
    ad = rig.animation_data_create()
    ad.action = act

    curves = {}
    for n in ORDER:
        cs = [act.fcurves.new('pose.bones["%s"].location' % n, index=i, action_group=n) for i in range(3)]
        cs += [act.fcurves.new('pose.bones["%s"].rotation_quaternion' % n, index=i, action_group=n)
               for i in range(4)]
        curves[n] = cs

    prev = {}
    diag = []
    last_tip = None
    for f in range(F_START, F_END + 1):
        S = pose_at(f)
        for n in ORDER:
            Bm = S.B[n]
            loc = Bm.translation
            q = Bm.to_quaternion()
            if n in prev:
                q.make_compatible(prev[n])
            prev[n] = q
            for c, v in zip(curves[n], (loc.x, loc.y, loc.z, q.w, q.x, q.y, q.z)):
                kp = c.keyframe_points.insert(f, v, options={'FAST'})
                kp.interpolation = 'LINEAR'
        if DIAG:
            tw = []
            for tn in ("upper_arm.L", "forearm.L", "hand.L", "upper_arm.R", "forearm.R"):
                qq = S.B[tn].to_quaternion()
                ang = math.degrees(2.0 * math.atan2(qq.y, qq.w))
                ang = (ang + 180.0) % 360.0 - 180.0
                tw.append("%s %5.0f" % (tn[:5] + tn[-2:], ang))
            if f % 3 == 0:
                diag.append("   f%02d twist " % f + " | ".join(tw))
            tip = S.P["fingers.L"] @ Vector((0.0, LEN["fingers.L"], 0.0))
            spd = 0.0 if last_tip is None else (tip - last_tip).length * 24.0
            last_tip = tip
            allz = []
            for n in ORDER:
                allz.append(S.P[n].translation.z)
                allz.append((S.P[n] @ Vector((0.0, LEN[n], 0.0))).z)
            headtip = S.P["head"] @ Vector((0.0, LEN["head"], 0.0))
            diag.append("f%02d T%6.1f fingL tip y%6.2f z%6.2f spd%5.1f  head z%5.2f  minz %6.3f" % (
                f, track(K_T, f), tip.y, tip.z, spd, headtip.z, min(allz)))
    for c in act.fcurves:
        c.update()

    act.use_frame_range = True
    act.frame_start = F_START
    act.frame_end = F_END
    act["speed_mps"] = 0.0
    sc = bpy.context.scene
    sc.frame_start = F_START
    sc.frame_end = F_END
    sc.frame_set(F_START)
    if DIAG:
        body = bpy.data.objects["body"]

        def mesh_pts():
            dg = bpy.context.evaluated_depsgraph_get()
            ev = body.evaluated_get(dg)
            me = ev.to_mesh()
            pts = [body.matrix_world @ v.co for v in me.vertices]
            ev.to_mesh_clear()
            return pts
        base = mesh_pts()
        idxL = [i for i, p in enumerate(base) if p.z < 0.05 and p.y > -0.4 and p.x > 0]
        idxR = [i for i, p in enumerate(base) if p.z < 0.05 and p.y > -0.4 and p.x < 0]
        mz = 9.0
        for f in range(F_START, F_END + 1):
            sc.frame_set(f)
            m = mesh_pts()
            mz = min(mz, min(p.z for p in m))
            if f % 4 == 1:
                diag.append("f%02d foot-vertex xy shift L %.3f R %.3f  (n=%d,%d)" % (
                    f, max((m[i] - base[i]).xy.length for i in idxL),
                    max((m[i] - base[i]).xy.length for i in idxR), len(idxL), len(idxR)))
        diag.append("mesh min z %.4f" % mz)
        print("DIAG reach_err_max leg %.4f arm %.4f" % (REACH_ERR[0], REACH_ERR[1]))
        print("\n".join(diag))


build()
