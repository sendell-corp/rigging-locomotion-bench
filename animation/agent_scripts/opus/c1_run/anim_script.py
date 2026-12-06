# Run cycle for the hexapod (criatura-1).  Blender 4.2:  blender -b rig.blend -P anim_script.py
#
# Alternating-tripod run (L1 R2 L3 / R1 L2 R3), in place, 24 fps.  Each foot is planted for 6 sampled
# frames (5 frames of stance, sweeping back at exactly speed_mps so it is fixed in the world while the
# harness moves the object forward) and swings for 7 frames; at every frame exactly one tripod is down,
# with a short aerial moment between frames.  Legs are solved analytically (coxa swing + femur/tibia
# two-bone IK + tarsus pivoting about its planted tip) and every bone is keyed on every frame, so the
# result is already "baked": only pose-bone location/rotation curves are written.

import math

try:
    import bpy
except ImportError:          # allows testing the solver outside Blender
    bpy = None

ACTION_NAME = "run"
FPS = 24
N = 12                       # cycle length in frames (frame 1+N == frame 1)
STANCE_FR = 5                # frames of ground contact per step (6 sampled frames on the ground)
SPEED = 1.50                 # m/s

P = dict(
    crouch=0.07,             # body lowered while running
    bob=0.012,               # vertical bounce (twice per cycle, lowest at mid-stance)
    sway=0.010,              # lateral sway toward the two-footed side of the tripod
    lean=math.radians(3.0),  # nose-down lean
    pitch_osc=math.radians(1.0),
    yaw=math.radians(2.5),
    roll=math.radians(1.2),
    lift=0.14,               # swing foot height
    lift_pow=1.2,
    tilt_gain=1.0,           # tarsus pivots about its planted tip, following the hip
    coxa_gain=0.5,           # coxa protraction/retraction share of the sweep
    swing_out=0.015,         # swing foot moves slightly outward to clear the other legs
    swing_tuck=math.radians(20.0),  # tarsus folds back (foot trailing) during the swing
    tuck_pow=2.0,
    smoother=False,          # swing fore-aft profile: smootherstep (True) or smoothstep
)

LEGS = {  # name: (chain, phase offset, fore-aft shift of the neutral foot position)
    "L1": (["coxa_front.L", "femur_front.L", "tibia_front.L", "tarsus_front.L", "foot_front.L", "toe_front.L"], 0.0, 0.03),
    "R2": (["coxa_mid.R", "femur_mid.R", "tibia_mid.R", "tarsus_mid.R", "foot_mid.R", "toe_mid.R"], 0.0, 0.0),
    "L3": (["coxa_back.L", "femur_back.L", "tibia_back.L", "tarsus_back.L", "foot_back.L", "toe_back.L"], 0.0, -0.08),
    "R1": (["coxa_front.R", "femur_front.R", "tibia_front.R", "tarsus_front.R", "foot_front.R", "toe_front.R"], 0.5, 0.10),
    "L2": (["coxa_mid.L", "femur_mid.L", "tibia_mid.L", "tarsus_mid.L", "foot_mid.L", "toe_mid.L"], 0.5, 0.02),
    "R3": (["coxa_back.R", "femur_back.R", "tibia_back.R", "tarsus_back.R", "foot_back.R", "toe_back.R"], 0.5, -0.08),
}

# ----------------------------------------------------------------------------------------- small math
def v_add(a, b): return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
def v_sub(a, b): return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
def v_mul(a, s): return [a[0] * s, a[1] * s, a[2] * s]
def v_dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def v_cross(a, b): return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
def v_len(a): return math.sqrt(v_dot(a, a))
def v_norm(a):
    l = v_len(a)
    return [a[0] / l, a[1] / l, a[2] / l]

def m3_mul(A, B): return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
def m3_T(A): return [[A[j][i] for j in range(3)] for i in range(3)]
def m3_vec(A, v): return [A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2] for i in range(3)]
def m3_cols(c0, c1, c2): return [[c0[i], c1[i], c2[i]] for i in range(3)]
I3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]

def rot_axis(axis, ang):
    x, y, z = v_norm(axis)
    c, s = math.cos(ang), math.sin(ang)
    C = 1.0 - c
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]

def m4(R, t): return [[R[0][0], R[0][1], R[0][2], t[0]], [R[1][0], R[1][1], R[1][2], t[1]],
                      [R[2][0], R[2][1], R[2][2], t[2]], [0.0, 0.0, 0.0, 1.0]]
def m4_R(M): return [row[:3] for row in M[:3]]
def m4_t(M): return [M[0][3], M[1][3], M[2][3]]
def m4_mul(A, B): return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
def m4_inv(M):  # rigid transforms only
    Rt = m3_T(m4_R(M))
    return m4(Rt, v_mul(m3_vec(Rt, m4_t(M)), -1.0))
def m4_pt(M, p): return v_add(m3_vec(m4_R(M), p), m4_t(M))
def m4_trans(t): return m4(I3, t)
def m4_rot_about(R, pivot): return m4(R, v_sub(pivot, m3_vec(R, pivot)))

def quat_from_m3(R):
    tr = R[0][0] + R[1][1] + R[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = [0.25 * s, (R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s]
    elif R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        s = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2.0
        q = [(R[2][1] - R[1][2]) / s, 0.25 * s, (R[0][1] + R[1][0]) / s, (R[0][2] + R[2][0]) / s]
    elif R[1][1] > R[2][2]:
        s = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2.0
        q = [(R[0][2] - R[2][0]) / s, (R[0][1] + R[1][0]) / s, 0.25 * s, (R[1][2] + R[2][1]) / s]
    else:
        s = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2.0
        q = [(R[1][0] - R[0][1]) / s, (R[0][2] + R[2][0]) / s, (R[1][2] + R[2][1]) / s, 0.25 * s]
    n = math.sqrt(sum(c * c for c in q))
    q = [c / n for c in q]
    return q if q[0] >= 0.0 else [-c for c in q]

def smoothstep(u): return u * u * (3.0 - 2.0 * u)
def smootherstep(u): return u * u * u * (u * (6.0 * u - 15.0) + 10.0)

# ----------------------------------------------------------------------------------------- the cycle
class Solver:
    def __init__(self, rest):
        # rest: name -> {"parent": str|None, "M": 4x4 rest matrix (armature space), "length": float}
        self.rest = rest
        self.local_cache = {}

    def M(self, b): return self.rest[b]["M"]
    def parent(self, b): return self.rest[b]["parent"]
    def head(self, b): return m4_t(self.M(b))
    def tail(self, b): return m4_pt(self.M(b), [0.0, self.rest[b]["length"], 0.0])

    def offset(self, b):  # parent_rest^-1 @ rest
        if b not in self.local_cache:
            p = self.parent(b)
            self.local_cache[b] = self.M(b) if p is None else m4_mul(m4_inv(self.M(p)), self.M(b))
        return self.local_cache[b]

    def base_pose(self, b, pose):  # pose of b with identity basis, given the parent's pose
        p = self.parent(b)
        return self.offset(b) if p is None else m4_mul(pose[p], self.offset(b))

    def local_rot(self, b, axis_arm, ang):  # rotation about an armature-space axis, as a basis rotation
        return rot_axis(m3_vec(m3_T(m4_R(self.M(b))), axis_arm), ang)

    def pose_with_rot(self, b, pose, R):
        return m4_mul(self.base_pose(b, pose), m4(R, [0.0, 0.0, 0.0]))

    def basis(self, b, pose):
        p = self.parent(b)
        if p is None:
            return m4_mul(m4_inv(self.M(b)), pose[b])
        return m4_mul(m4_inv(self.offset(b)), m4_mul(m4_inv(pose[p]), pose[b]))

    # ---- body
    def body(self, ph, pose, info):
        tau = 2.0 * math.pi
        pm = STANCE_FR / (2.0 * N)            # mid-stance of tripod A
        a1 = tau * (ph - pm)                  # once per cycle
        a2 = 2.0 * a1                         # once per step
        X, Y, Z = [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]

        tz = -P["crouch"] - P["bob"] * math.cos(a2)
        tx = P["sway"] * math.cos(a1)
        pitch = P["lean"] + P["pitch_osc"] * math.sin(a2)
        yaw = P["yaw"] * math.sin(a1)
        roll = P["roll"] * math.cos(a1)
        R = m3_mul(rot_axis(Z, yaw), m3_mul(rot_axis(X, pitch), rot_axis(Y, roll)))
        pivot = self.head("thorax")
        pose["thorax"] = m4_mul(m4_trans([tx, 0.0, tz]), m4_mul(m4_rot_about(R, pivot), self.M("thorax")))
        info["body"] = (tx, tz, yaw, pitch)

        def put(b, rx=0.0, ry=0.0, rz=0.0):
            Rb = m3_mul(self.local_rot(b, Z, rz), m3_mul(self.local_rot(b, X, rx), self.local_rot(b, Y, ry)))
            pose[b] = self.pose_with_rot(b, pose, Rb)

        put("metathorax", rx=-0.3 * P["pitch_osc"] * math.sin(a2 - 0.6), rz=-0.25 * yaw)
        put("prothorax", rx=0.4 * P["pitch_osc"] * math.sin(a2 - 0.5), rz=-0.3 * P["yaw"] * math.sin(a1 - 0.5))
        for i, b in enumerate(["abdomen_1", "abdomen_2", "abdomen_3", "abdomen_4"]):
            lag = 0.7 * (i + 1)
            put(b, rx=math.radians(-1.5) + math.radians(1.6) * math.sin(a2 - lag),
                rz=-math.radians(2.0) * math.sin(a1 - lag))
        # head stabilised against the body motion, slight look-up to offset the lean
        put("neck", rx=-0.5 * P["lean"] - 0.6 * P["pitch_osc"] * math.sin(a2 - 0.3), rz=-0.35 * yaw)
        put("head", rx=-0.3 * P["lean"] + math.radians(1.5) * math.sin(a2 - 0.9), rz=-0.3 * yaw)
        # antennae swept back, whipping with a travelling lag
        for side, sgn in (("L", 1.0), ("R", -1.0)):
            for i in range(1, 7):
                lag = 0.55 * i
                rx = (math.radians(-12.0) if i == 1 else math.radians(-3.0)) \
                    + math.radians(1.6 + 0.3 * i) * math.sin(a1 - lag) + math.radians(1.0) * math.sin(a2 - lag)
                rz = sgn * (math.radians(4.0) if i == 1 else 0.0) + math.radians(1.5) * math.sin(a1 - lag)
                put("antenna_%d.%s" % (i, side), rx=rx, rz=rz)
            open_ = math.radians(6.0) + math.radians(5.0) * math.sin(a2 - 1.2)
            put("mandible_1." + side, rz=sgn * -open_ * 0.5)
            put("mandible_2." + side, rz=sgn * -open_ * 0.5)

    # ---- one leg
    def foot_target(self, chain, phase_off, shift, ph):
        tarsus = chain[3]
        C_rest = self.tail(tarsus)
        Cn = [C_rest[0], C_rest[1] + shift, C_rest[2]]
        p = (ph + phase_off) % 1.0
        sig = STANCE_FR / float(N)
        S = SPEED * STANCE_FR / FPS            # stance sweep (local)
        if p <= sig + 1e-9:
            y = Cn[1] + S * (p / sig - 0.5)
            return [Cn[0], y, Cn[2]], 0.0, Cn, C_rest, True
        u = (p - sig) / (1.0 - sig)
        T_sw = (1.0 - sig) * N / FPS
        D = SPEED * N / FPS
        s = smootherstep(u) if P["smoother"] else smoothstep(u)
        y = Cn[1] + 0.5 * S + SPEED * T_sw * u - D * s
        bump = math.sin(math.pi * u) ** P["lift_pow"]
        h = P["lift"] * bump
        out = math.copysign(1.0, Cn[0]) * P["swing_out"] * bump
        return [Cn[0] + out, y, Cn[2] + h], u, Cn, C_rest, False

    def leg(self, chain, phase_off, shift, ph, pose, info):
        coxa, femur, tibia, tarsus, foot, toe = chain
        C, u, Cn, C_rest, stance = self.foot_target(chain, phase_off, shift, ph)
        dy = C[1] - Cn[1]
        side = math.copysign(1.0, Cn[0])
        Z = [0.0, 0.0, 1.0]

        # coxa protraction / retraction about the body's vertical
        r = abs(self.tail(coxa)[0] - self.head(coxa)[0]) + 0.15
        alpha = side * P["coxa_gain"] * math.atan2(dy, r)
        pose[coxa] = self.pose_with_rot(coxa, pose, self.local_rot(coxa, Z, alpha))

        # base (rest-relative) femur / tibia under the moved coxa
        Pf0 = self.base_pose(femur, pose)
        Pt0 = m4_mul(Pf0, self.offset(tibia))
        H = m4_t(Pf0)
        K0 = m4_t(Pt0)
        T0 = m4_pt(Pt0, [0.0, self.rest[tibia]["length"], 0.0])
        Lf = v_len(v_sub(K0, H))
        Lt = v_len(v_sub(T0, K0))

        # tarsus pivots about its tip (the planted point), leaning to follow the hip
        hgt = 0.7
        theta = P["tilt_gain"] * math.atan2(dy, hgt)
        tuck = 0.0 if stance else P["swing_tuck"] * math.sin(math.pi * u) ** P["tuck_pow"]
        theta += tuck
        Rtil = rot_axis([1.0, 0.0, 0.0], theta)
        T = v_add(C, m3_vec(Rtil, v_sub(self.head(tarsus), C_rest)))

        # two-bone IK femur/tibia: hip H -> ankle T, knee kept on the rest side
        d = v_sub(T, H)
        Dl = v_len(d)
        reach = Lf + Lt
        info.setdefault("ext", []).append(Dl / reach)
        Dc = min(max(Dl, abs(Lf - Lt) + 1e-4), reach * 0.9995)
        dn = v_mul(d, 1.0 / Dl)
        if Dc != Dl:
            T = v_add(H, v_mul(dn, Dc))
        a = (Lf * Lf - Lt * Lt + Dc * Dc) / (2.0 * Dc)
        hk = math.sqrt(max(Lf * Lf - a * a, 0.0))
        d0 = v_norm(v_sub(T0, H))
        k0 = v_sub(K0, H)
        pole = v_sub(k0, v_mul(d0, v_dot(k0, d0)))
        pole = v_sub(pole, v_mul(dn, v_dot(pole, dn)))
        K = v_add(H, v_add(v_mul(dn, a), v_mul(v_norm(pole), hk)))

        e2 = v_norm(v_cross(v_sub(K0, H), v_sub(T0, H)))
        f2 = v_norm(v_cross(v_sub(K, H), v_sub(T, H)))
        e1, f1 = v_norm(v_sub(K0, H)), v_norm(v_sub(K, H))
        Rf = m3_mul(m3_cols(f1, f2, v_cross(f1, f2)), m3_T(m3_cols(e1, e2, v_cross(e1, e2))))
        pose[femur] = m4(m3_mul(Rf, m4_R(Pf0)), H)
        g1, h1 = v_norm(v_sub(T0, K0)), v_norm(v_sub(T, K))
        Rt = m3_mul(m3_cols(h1, f2, v_cross(h1, f2)), m3_T(m3_cols(g1, e2, v_cross(g1, e2))))
        pose[tibia] = m4(m3_mul(Rt, m4_R(Pt0)), K)

        # tarsus: rotate the rest tarsus about its tip by the tilt, then carry it to the target
        Ttar = m4_mul(m4_trans(C), m4_mul(m4(Rtil, [0.0, 0.0, 0.0]), m4_trans(v_mul(C_rest, -1.0))))
        pose[tarsus] = m4_mul(Ttar, self.M(tarsus))
        # foot pad keeps its rest orientation in the world while planted; in the air it follows the tuck
        Tf = m4_mul(m4_trans(C), m4_mul(m4(rot_axis([1.0, 0.0, 0.0], tuck), [0.0, 0.0, 0.0]),
                                        m4_trans(v_mul(C_rest, -1.0))))
        pose[foot] = m4_mul(Tf, self.M(foot))
        pose[toe] = m4_mul(Tf, self.M(toe))
        info.setdefault("feet", {})[chain[4]] = (C, stance)

    def frame(self, f):
        ph = ((f - 1) % N) / float(N)
        pose, info = {}, {}
        self.body(ph, pose, info)
        for name, (chain, off, shift) in LEGS.items():
            self.leg(chain, off, shift, ph, pose, info)
        bases = {b: self.basis(b, pose) for b in pose}
        return bases, pose, info


# ----------------------------------------------------------------------------------------- Blender side
def main():
    scene = bpy.context.scene
    scene.render.fps = FPS
    scene.render.fps_base = 1.0
    rig = bpy.data.objects["rig"]
    rest = {}
    for b in rig.data.bones:
        rest[b.name] = {"parent": b.parent.name if b.parent else None,
                        "M": [list(r) for r in b.matrix_local], "length": b.length}
    solver = Solver(rest)

    old = bpy.data.actions.get(ACTION_NAME)
    if old is not None:
        bpy.data.actions.remove(old)
    act = bpy.data.actions.new(ACTION_NAME)
    if rig.animation_data is None:
        rig.animation_data_create()
    rig.animation_data.action = act

    frames = list(range(1, N + 2))
    keys = {}
    for f in frames:
        bases, _, _ = solver.frame(f)
        for b, B in bases.items():
            keys.setdefault(b, []).append((f, m4_t(B), quat_from_m3(m4_R(B))))

    for b, ks in keys.items():
        pb = rig.pose.bones[b]
        pb.rotation_mode = 'QUATERNION'
        base = 'pose.bones["%s"]' % b
        for path, n, get in (("location", 3, lambda k, i: k[1][i]),
                             ("rotation_quaternion", 4, lambda k, i: k[2][i])):
            for i in range(n):
                fc = act.fcurves.new(base + "." + path, index=i, action_group=b)
                fc.keyframe_points.add(len(ks))
                for j, k in enumerate(ks):
                    kp = fc.keyframe_points[j]
                    kp.co = (k[0], get(k, i))
                    kp.interpolation = 'LINEAR'
                fc.update()

    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    act["speed_mps"] = SPEED
    scene.frame_start = 1
    scene.frame_end = N
    scene.frame_set(1)


if bpy is not None:
    main()
