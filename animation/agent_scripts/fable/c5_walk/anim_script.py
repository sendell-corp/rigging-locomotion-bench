# Knuckle-walk cycle for the brute gorilla rig (Blender 4.2).
#   blender -b rig.blend -P anim_script.py
# Builds ONE action "walk" on the armature "rig": in-place, looping, 4-beat lateral-sequence
# knuckle-walk.  Everything is solved analytically (FK body + two-bone IK limbs) in armature
# space and baked straight into pose-bone keyframes (no constraints / helpers left behind).
import math

try:
    import bpy
except ImportError:  # local dry-run without Blender (uses inspect_dump.json)
    bpy = None

# ----------------------------------------------------------------------------- timing
FPS = 24
N = 32                      # cycle length in frames (frames 1..N loop, frame 1+N == frame 1)
STRIDE = 1.0                # metres travelled per cycle
SPEED = STRIDE * FPS / N    # 0.75 m/s
BETA = 0.75                 # duty factor: always three limbs on the ground
# touchdown phases, lateral sequence: left foot, left hand, right foot, right hand
TD = {"LL": 0.0, "HL": 0.25, "LR": 0.5, "HR": 0.75}

# ----------------------------------------------------------------------------- body
DROP_P = 0.070              # pelvis carried lower than rest (bent-knee ape gait)
DROP_C = 0.015              # chest drop
BOB_P = 0.014
BOB_C = 0.012
SWAY = 0.060                # lateral weight shift of the whole body
YAW_P = math.radians(4.0)   # pelvis yaw (hip follows its foot)
YAW_C = math.radians(5.0)   # shoulder girdle yaw
ROLL_P = math.radians(2.0)
ROLL_C = math.radians(2.5)
ROLL0 = math.radians(-2.0)  # evens out the unequal rest legs
CLAV_PRO = math.radians(8.0)
CLAV_ELEV = math.radians(1.0)

# ----------------------------------------------------------------------------- limbs
ANKLE_REACH = {".L": 0.40, ".R": 0.37}   # ankle lands this far ahead of its hip (rest hip y)
Y_WRIST_FRONT = -0.74       # wrist y at touchdown
FOOT_LIFT = 0.08
HAND_LIFT = 0.08
SWING_ACC = 0.375           # fraction of the swing spent accelerating (and again braking)
# Planted pose.  The creature stands on its toe pads and knuckles: foot+toe (hand+fingers) are
# tipped as one rigid block about the ball (knuckle) joint so that the skin touching the ground
# belongs only to those bones and therefore stays perfectly still while the limb rolls over it.
D2R = math.pi / 180.0
FOOT_PLANT = {".L": (16.0 * D2R, -0.012), ".R": (16.0 * D2R, 0.0)}    # (pitch, dz)
HAND_PLANT = (18.0 * D2R, 0.004)
HAND_SWING_PITCH = 5.0 * D2R   # wrist leads, then the knuckles reach
LEG_MAX = 0.995             # max extension ratio allowed for the IK chains
ARM_MAX = 0.992             # beyond this the clavicle lets the shoulder follow the hand
KNEE_POLE = (0.12, -1.0, 0.0)   # x is multiplied by side
ELBOW_POLE = (0.62, 0.78, 0.0)


# ----------------------------------------------------------------------------- tiny math
def vadd(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def vsub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def vmul(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def vlen(a): return math.sqrt(dot(a, a))
def vnorm(a):
    l = vlen(a)
    return (a[0] / l, a[1] / l, a[2] / l)

def mmul(A, B):
    return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)) for i in range(3))
def mvec(A, v):
    return (A[0][0] * v[0] + A[0][1] * v[1] + A[0][2] * v[2],
            A[1][0] * v[0] + A[1][1] * v[1] + A[1][2] * v[2],
            A[2][0] * v[0] + A[2][1] * v[1] + A[2][2] * v[2])
def mT(A): return tuple(tuple(A[j][i] for j in range(3)) for i in range(3))
IDENT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
def from_cols(a, b, c): return ((a[0], b[0], c[0]), (a[1], b[1], c[1]), (a[2], b[2], c[2]))

def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))
def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))
def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))
def rot_axis(n, a):
    c, s = math.cos(a), math.sin(a)
    x, y, z = n
    return ((c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s),
            (y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s),
            (z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)))
def euler(yaw, roll, pitch): return mmul(rot_z(yaw), mmul(rot_y(roll), rot_x(pitch)))

# rigid transform = (R, t): x -> R x + t   (armature space, rest -> posed)
def xf_apply(M, p): return vadd(mvec(M[0], p), M[1])
def xf_mul(A, B): return (mmul(A[0], B[0]), vadd(mvec(A[0], B[1]), A[1]))
def xf_about(pivot, R): return (R, vsub(pivot, mvec(R, pivot)))
def xf_to(R, src, dst): return (R, vsub(dst, mvec(R, src)))   # rotation R taking point src to dst

def mat_to_quat(m):
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = (0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        q = ((m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        q = ((m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
        q = ((m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s)
    l = math.sqrt(sum(c * c for c in q))
    q = tuple(c / l for c in q)
    return q if q[0] >= 0.0 else tuple(-c for c in q)

def smoothstep(x):
    x = 0.0 if x < 0.0 else (1.0 if x > 1.0 else x)
    return x * x * (3.0 - 2.0 * x)

def c1(x): return math.cos(2.0 * math.pi * x)
def c2(x): return math.cos(4.0 * math.pi * x)


# ----------------------------------------------------------------------------- rest data
def load_rest():
    """name -> dict(R=3x3 rest rotation, head, tail, parent) in armature space."""
    rest = {}
    if bpy is not None:
        for b in bpy.data.objects["rig"].data.bones:
            m = b.matrix_local
            rest[b.name] = {"R": tuple(tuple(m[i][j] for j in range(3)) for i in range(3)),
                            "head": tuple(b.head_local), "tail": tuple(b.tail_local),
                            "parent": b.parent.name if b.parent else None}
    else:
        import json
        for b in json.load(open("inspect_dump.json"))["bones"]:
            m = b["matrix"]
            rest[b["name"]] = {"R": tuple(tuple(m[i][j] for j in range(3)) for i in range(3)),
                               "head": tuple(b["head"]), "tail": tuple(b["tail"]), "parent": b["parent"]}
    return rest


# ----------------------------------------------------------------------------- limb helpers
def limb_phase(phi, td):
    """-> (p, in_stance, s, u, g): cycle phase since touchdown, stance/swing progress, swing ease."""
    p = (phi - td) % 1.0
    if p < BETA - 1e-9:
        return p, True, p / BETA, 0.0, 0.0
    u = min(1.0, max(0.0, (p - BETA) / (1.0 - BETA)))
    # accelerate, cruise, brake at constant rates: no acceleration spikes (no pops)
    r = SWING_ACC
    vp = 1.0 / (1.0 - r)
    if u < r:
        g = vp * u * u / (2.0 * r)
    elif u <= 1.0 - r:
        g = vp * (u - 0.5 * r)
    else:
        g = 1.0 - vp * (1.0 - u) ** 2 / (2.0 * r)
    return p, False, 1.0, u, g

def lift_shape(u):
    return math.sin(math.pi * u) if u > 0.0 else 0.0

def bump(u):
    s = math.sin(math.pi * u)
    return s * s

def two_bone_ik(a0, b0, c0, a, c, pole, max_ratio):
    """Rest joints a0-b0-c0, posed root a, target c.  -> (M_upper, M_lower, reached_c, ratio)."""
    l1, l2 = vlen(vsub(b0, a0)), vlen(vsub(c0, b0))
    e1 = vnorm(vsub(c0, a0))
    off = vsub(vsub(b0, a0), vmul(e1, dot(vsub(b0, a0), e1)))
    e3 = cross(e1, vnorm(off))
    ac = vsub(c, a)
    d_raw = vlen(ac)
    d = min(d_raw, max_ratio * (l1 + l2))
    f1 = vnorm(ac)
    f2 = vnorm(vsub(pole, vmul(f1, dot(pole, f1))))
    f3 = cross(f1, f2)
    ca = (l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d)
    ca = max(-1.0, min(1.0, ca))
    sa = math.sqrt(1.0 - ca * ca)
    b = vadd(a, vadd(vmul(f1, l1 * ca), vmul(f2, l1 * sa)))
    c_eff = vadd(a, vmul(f1, d))
    t1 = vnorm(vsub(b0, a0)); t2 = cross(e3, t1)
    s1 = vnorm(vsub(b, a)); s2 = cross(f3, s1)
    R_up = mmul(from_cols(s1, s2, f3), mT(from_cols(t1, t2, e3)))
    q1 = vnorm(vsub(c0, b0)); q2 = cross(e3, q1)
    r1 = vnorm(vsub(c_eff, b)); r2 = cross(f3, r1)
    R_lo = mmul(from_cols(r1, r2, f3), mT(from_cols(q1, q2, e3)))
    return xf_to(R_up, a0, a), xf_to(R_lo, b0, b), c_eff, d_raw / (l1 + l2)


# ----------------------------------------------------------------------------- the pose
def solve_pose(phi, rest, diag=None):
    """-> name -> (R, t) rigid transform (rest armature space -> posed armature space)."""
    H = lambda n: rest[n]["head"]
    M = {}

    # ---- trunk -------------------------------------------------------------
    sway = -SWAY * c1(phi - 0.84)                    # to the right while the left limbs step
    yaw_p = -YAW_P * c1(phi + 0.02)                  # left hip forward at left-foot touchdown
    yaw_c = -YAW_C * c1(phi - 0.25 + 0.02)           # left shoulder forward at left-hand touchdown
    dz_p = -DROP_P - BOB_P * c2(phi - 0.07)          # sinks after each foot touchdown
    dz_c = -DROP_C - BOB_C * c2(phi - 0.32)          # sinks after each hand touchdown
    lever = H("root")[1] - H("clavicle.L")[1]
    pitch = -(dz_c - dz_p) / lever
    roll_p = ROLL0 + ROLL_P * c1(phi - 0.875)        # swing-side hip sags
    roll_c = ROLL_C * c1(phi - 0.125)                # swing-side shoulder sags
    M["root"] = xf_mul(((IDENT), (sway, 0.0, dz_p)), xf_about(H("root"), euler(yaw_p, roll_p, pitch)))
    Rs = euler((yaw_c - yaw_p) / 3.0, (roll_c - roll_p) / 3.0, 0.0)
    prev = "root"
    for n in ("spine_1", "spine_2", "spine_3"):
        M[n] = xf_mul(M[prev], xf_about(H(n), Rs))
        prev = n
    M["spine_4"] = M["spine_3"]
    # head stays level and looks ahead; a small delayed nod follows the chest
    nod = math.radians(1.5) * c2(phi - 0.40)
    Rn = euler(-0.45 * yaw_c, -0.45 * roll_c, -0.5 * pitch + 0.5 * nod)
    M["neck"] = xf_mul(M["spine_4"], xf_about(H("neck"), Rn))
    M["head"] = xf_mul(M["neck"], xf_about(H("head"), Rn))

    # ---- hind legs -----------------------------------------------------------
    for sfx, side, key in ((".L", 1.0, "LL"), (".R", -1.0, "LR")):
        thigh, shin, foot, toe = "thigh" + sfx, "shin" + sfx, "foot" + sfx, "toe" + sfx
        h0, k0, a0, b0 = H(thigh), H(shin), H(foot), H(toe)
        p, st, s, u, g = limb_phase(phi, TD[key])
        plant, dz = FOOT_PLANT[sfx]
        heel = mvec(rot_x(plant), vsub(a0, b0))                       # ball -> ankle when planted
        ball = (b0[0], h0[1] - ANKLE_REACH[sfx] - heel[1] + STRIDE * (p - g), b0[2] + dz + FOOT_LIFT * lift_shape(u))
        hip = xf_apply(M["root"], h0)
        ankle = vadd(ball, heel)                                      # the foot block keeps its planted tilt
        pole = (KNEE_POLE[0] * side, KNEE_POLE[1], KNEE_POLE[2])
        M[thigh], M[shin], reached, ratio = two_bone_ik(h0, k0, a0, hip, ankle, pole, LEG_MAX)
        if diag is not None and ratio > LEG_MAX:
            diag.append("%s LEG OUT OF REACH %.4f at phi=%.3f" % (key, ratio, phi))
        M[foot] = M[toe] = xf_to(rot_x(plant), b0, ball)
        if diag is not None:
            diag.append(("ratio", key, phi, ratio))

    # ---- arms ----------------------------------------------------------------
    for sfx, side, key in ((".L", 1.0, "HL"), (".R", -1.0, "HR")):
        clav, upper, fore, hand, fing = ("clavicle" + sfx, "upper_arm" + sfx, "forearm" + sfx,
                                         "hand" + sfx, "fingers" + sfx)
        c0, s0, e0, w0, k0 = H(clav), H(upper), H(fore), H(hand), H(fing)
        p, st, s, u, g = limb_phase(phi, TD[key])
        plant, dz = HAND_PLANT
        palm = mvec(rot_x(plant), vsub(w0, k0))                       # knuckle -> wrist when planted
        knuckle = (k0[0] + side * 0.03 * bump(u), Y_WRIST_FRONT - palm[1] + STRIDE * (p - g),
                   k0[2] + dz + HAND_LIFT * lift_shape(u))
        if st:
            pro = CLAV_PRO * math.cos(math.pi * s)                    # shoulder rides over the planted fist
            elev = CLAV_ELEV * math.sin(math.pi * s) ** 2
        else:
            pro = -CLAV_PRO * math.cos(math.pi * smoothstep(u))
            elev = 0.0
        hp = fp = plant + HAND_SWING_PITCH * math.sin(2.0 * math.pi * u) * bump(u)
        wrist = vadd(knuckle, mvec(rot_x(hp), vsub(w0, k0)))
        Rc = mmul(rot_z(-side * pro), rot_y(-side * elev))
        Mc = xf_mul(M["spine_4"], xf_about(c0, Rc))
        sh = xf_apply(Mc, s0)
        reach = ARM_MAX * (vlen(vsub(e0, s0)) + vlen(vsub(w0, e0)))
        if vlen(vsub(wrist, sh)) > reach:                              # safety net: shoulder follows the hand
            cpos = xf_apply(Mc, c0)
            axis = vnorm(cross(vsub(sh, cpos), vsub(wrist, cpos)))
            lo, hi = 0.0, 0.6
            for _ in range(30):
                mid = 0.5 * (lo + hi)
                trial = vadd(cpos, mvec(rot_axis(axis, mid), vsub(sh, cpos)))
                if vlen(vsub(wrist, trial)) > reach:
                    lo = mid
                else:
                    hi = mid
            Mc = xf_mul(xf_about(cpos, rot_axis(axis, hi)), Mc)
            sh = xf_apply(Mc, s0)
            if diag is not None:
                diag.append("%s clavicle safety +%.1f deg at phi=%.3f" % (key, hi / D2R, phi))
        M[clav] = Mc
        pole = (ELBOW_POLE[0] * side, ELBOW_POLE[1], ELBOW_POLE[2])
        M[upper], M[fore], reached, ratio = two_bone_ik(s0, e0, w0, sh, wrist, pole, 0.999)
        if diag is not None and ratio > 0.999:
            diag.append("%s ARM OUT OF REACH %.4f at phi=%.3f" % (key, ratio, phi))
        M[hand] = xf_to(rot_x(hp), k0, knuckle)
        M[fing] = xf_to(rot_x(fp), k0, knuckle)
        if diag is not None:
            diag.append(("ratio", key, phi, ratio))
    return M


def to_channels(M, rest):
    """Skin transforms -> per-bone (location, quaternion) of matrix_basis."""
    out = {}
    for n, r in rest.items():
        R0, h0 = r["R"], r["head"]
        if r["parent"] is None:
            Rm, tm = M[n]
        else:
            Rp, tp = M[r["parent"]]
            Rpi = mT(Rp)
            Rm = mmul(Rpi, M[n][0])
            tm = mvec(Rpi, vsub(M[n][1], tp))
        Rb = mmul(mT(R0), mmul(Rm, R0))
        loc = mvec(mT(R0), vsub(vadd(mvec(Rm, h0), tm), h0))
        out[n] = (loc, mat_to_quat(Rb))
    return out


def bake(rest):
    """-> list over frames 1..N+1 of name -> (loc, quat); the last frame repeats the first."""
    frames = []
    for k in range(N):
        frames.append(to_channels(solve_pose(k / float(N), rest), rest))
    for k in range(1, N):                       # keep quaternion signs continuous
        for n in rest:
            q0, q1 = frames[k - 1][n][1], frames[k][n][1]
            if sum(a * b for a, b in zip(q0, q1)) < 0.0:
                frames[k][n] = (frames[k][n][0], tuple(-c for c in q1))
    frames.append(dict(frames[0]))
    return frames


def build_action():
    rig = bpy.data.objects["rig"]
    rest = load_rest()
    frames = bake(rest)
    old = bpy.data.actions.get("walk")
    if old is not None:
        bpy.data.actions.remove(old)
    act = bpy.data.actions.new("walk")
    rig.animation_data_create()
    rig.animation_data.action = act
    for pb in rig.pose.bones:
        pb.rotation_mode = "QUATERNION"
        chans = [('pose.bones["%s"].rotation_quaternion' % pb.name, 4, 1)]
        if pb.parent is None:
            chans.append(('pose.bones["%s"].location' % pb.name, 3, 0))
        for path, size, which in chans:
            for idx in range(size):
                fc = act.fcurves.new(data_path=path, index=idx, action_group=pb.name)
                fc.keyframe_points.add(len(frames))
                for k, fr in enumerate(frames):
                    kp = fc.keyframe_points[k]
                    kp.co = (1.0 + k, fr[pb.name][which][idx])
                    kp.interpolation = "LINEAR"
                fc.update()
    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    act.use_cyclic = True
    act.use_fake_user = True
    act["speed_mps"] = float(SPEED)
    sc = bpy.context.scene
    sc.render.fps = FPS
    sc.frame_start = 1
    sc.frame_end = N
    sc.frame_set(1)
    print("walk: %d frames, speed %.3f m/s" % (N, SPEED))


if bpy is not None:
    build_action()
