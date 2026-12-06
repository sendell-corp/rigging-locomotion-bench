# Centaur "walk": in-place looping 4-beat lateral-sequence walk (HL -> FL -> HR -> FR).
# Everything is computed analytically (planar 3-segment IK per leg + FK for the rest) and
# written straight into pose-bone keyframes, one key per frame: nothing to bake, no constraints.
# Each hoof stays flat and world-fixed while the body passes over it, rolls over its toe tip
# (heel-off), then swings one stride forward; the body speed is exactly S / stance time.
import bpy, math
from mathutils import Matrix, Vector, Quaternion

ACTION = "walk"
FPS = 24
N = 24            # frames per cycle
ST = 17           # frames from landing to toe-off per leg (duty 0.71)
S = 0.66          # stance travel of a foot relative to the body (m)
V = S * FPS / ST  # stride speed (m/s)
TAU = 2.0 * math.pi
X, Y, Z = Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1))
rad = math.radians

# body
DH, AH, TH = 0.045, 0.012, 0.29     # hip drop, hip bob amplitude, phase of hip high point
DS, AS, TS = 0.046, 0.022, 0.571    # same for the shoulders of the horse body
AX, AR, AW = 0.018, rad(1.3), rad(1.5)   # lateral sway, roll, yaw of the pelvis
# swing
NB = 3                                   # heel-off frames before toe-off (hoof rolls over its toe tip)
WIN = N - ST + NB                        # frames from heel-off to landing
HC = {"fore": 0.052, "hind": 0.052}      # clearance of the toe tip in swing
HP = {"fore": rad(35), "hind": rad(32)}  # hoof pitch (toe down) from heel-off through the swing
ELB = rad(28)                            # extra elbow flexion in swing (fore)
SG, SGS = rad(12), rad(10)               # stifle angle in stance, extra in swing (hind)

rig = bpy.data.objects["rig"]
body = bpy.data.objects["body"]
bones = rig.data.bones
REST = {b.name: b.matrix_local.copy() for b in bones}
RR = {n: m.to_3x3() for n, m in REST.items()}
PAR = {b.name: (b.parent.name if b.parent else None) for b in bones}
LEN = {b.name: b.length for b in bones}
REL = {n: REST[PAR[n]].inverted() @ REST[n] for n in REST if PAR[n]}

LEGS = {
    "HL": dict(pre="hind", side="L", k0=0, yc=0.43, x=0.235),
    "FL": dict(pre="fore", side="L", k0=6, yc=-0.57, x=0.228),
    "HR": dict(pre="hind", side="R", k0=12, yc=0.43, x=-0.235),
    "FR": dict(pre="fore", side="R", k0=18, yc=-0.57, x=-0.228),
}
SEG = {"fore": ["upper", "lower", "cannon", "hoof", "toe"], "hind": ["thigh", "shin", "cannon", "hoof", "toe"]}
VG = {g.name: g.index for g in body.vertex_groups}


def group_verts(name, wmin=0.5):
    gi = VG.get(name, -1)
    return [v.index for v in body.data.vertices if any(g.group == gi and g.weight > wmin for g in v.groups)]


for L in LEGS.values():
    ch = ["%s_%s.%s" % (L["pre"], s, L["side"]) for s in SEG[L["pre"]]]
    L["ch"] = ch
    vec = [RR[n] @ Vector((0, LEN[n], 0)) for n in ch[:3]]
    L["l"] = [math.hypot(v.y, v.z) for v in vec]
    L["psi0"] = [math.atan2(v.y, -v.z) for v in vec]
    L["dx0"] = sum(v.x for v in vec)
    fet = REST[ch[3]].translation
    L["zF"] = fet.z
    L["verts"] = group_verts(ch[4])
    co = [body.data.vertices[i].co for i in L["verts"]]
    zmin = min(c.z for c in co)
    # bottom corners of the hoof relative to the fetlock (toe corner, heel corner), in the sagittal plane
    L["corners"] = [(min(c.y for c in co) - fet.y, zmin - fet.z), (max(c.y for c in co) - fet.y, zmin - fet.z)]


def ease(s):
    return s * s * (3 - 2 * s)


def bump(s, end=1.0, p=1.0):
    u = min(s / end, 1.0)
    return max(0.0, math.sin(math.pi * u)) ** p


def foot_target(L, f):
    """fetlock target in armature space, hoof pitch, swing parameter s (0 on the ground) and
    parameter u of the heel-off .. landing window (0 while the hoof is flat on the ground).
    The hoof rolls about its toe tip: the toe tip stays put until toe-off (k == ST), then travels one
    stride in the world while the body advances."""
    k = (f - L["k0"]) % N
    yf = L["yc"] - S / 2
    if k <= ST - NB:
        return Vector((L["x"], yf + S * k / ST, L["zF"])), 0.0, 0.0, 0.0
    cy, cz = L["corners"][0]
    u = (k - (ST - NB)) / WIN
    a = HP[L["pre"]] * bump(u, 1.0, 3.0)
    if k <= ST:
        s, y, c = 0.0, yf + S * k / ST, 0.0
    else:
        s = (k - ST) / (N - ST)
        y = yf + S - (S * N / ST) * ease(s) + (S / ST) * (N - ST) * s
        c = HC[L["pre"]] * bump(s, 1.0, 0.9)
    y += cy * (1 - math.cos(a)) + cz * math.sin(a)
    z = L["zF"] + c + cz * (1 - math.cos(a)) - cy * math.sin(a)
    return Vector((L["x"], y, z)), a, s, u


def acos(c):
    return math.acos(max(-1.0, min(1.0, c)))


def solve_leg(L, H, F, ah, s, Rp, psi_u=None):
    """returns basis quaternions for the 3 long bones + hoof, the reached fetlock position and the
    sagittal angle of the first bone"""
    ch, (l0, l1, l2) = L["ch"], L["l"]
    dx, dy, dz = F.x - H.x, F.y - H.y, F.z - H.z
    zs = -math.sqrt(max(dz * dz + dx * dx - L["dx0"] ** 2, 1e-9))
    beta = math.atan2(L["dx0"], -zs) - math.atan2(dx, -dz)
    d = math.hypot(dy, zs)
    psiT = math.atan2(dy, -zs)
    if L["pre"] == "fore":
        # stance: straight carpus, the elbow takes the length change.  Off the ground: the upper bone
        # follows a smooth prescribed angle and the carpus folds (knee forward) to reach the fetlock.
        A, B = l0, l1 + l2
        p0 = None
        if psi_u is not None:
            ey, ez = dy - A * math.sin(psi_u), zs + A * math.cos(psi_u)
            Bs = math.hypot(ey, ez)
            if Bs < B * 0.99999:
                kap = acos((Bs * Bs - l1 * l1 - l2 * l2) / (2 * l1 * l2))
                p0 = psi_u
                p1 = math.atan2(ey, -ez) - math.atan2(l2 * math.sin(kap), l1 + l2 * math.cos(kap))
                p2 = p1 + kap
        if p0 is None:
            d = min(d, (A + B) * 0.9997)
            p0 = psiT + acos((A * A + d * d - B * B) / (2 * A * d))
            p1 = p2 = psiT - acos((B * B + d * d - A * A) / (2 * B * d))
    else:
        sig = SG + SGS * bump(s)
        A = math.sqrt(l0 * l0 + l1 * l1 + 2 * l0 * l1 * math.cos(sig))
        eps = math.atan2(l1 * math.sin(sig), l0 + l1 * math.cos(sig))
        B = l2
        d = min(d, (A + B) * 0.9997)
        p0 = psiT + acos((A * A + d * d - B * B) / (2 * A * d)) - eps
        p1 = p0 + sig
        p2 = psiT - acos((B * B + d * d - A * A) / (2 * B * d))
    Ryb = Matrix.Rotation(beta, 3, 'Y')
    out, pos = {}, H.copy()
    for i, p in enumerate((p0, p1, p2)):
        n = ch[i]
        M = Ryb @ Matrix.Rotation(p - L["psi0"][i], 3, 'X') @ RR[n]
        out[n] = ((Rp @ REL[n].to_3x3()).transposed() @ M).to_quaternion()
        pos = pos + M @ Vector((0, LEN[n], 0))
        Rp = M
    n = ch[3]
    M = Matrix.Rotation(ah, 3, 'X') @ RR[n]
    out[n] = ((Rp @ REL[n].to_3x3()).transposed() @ M).to_quaternion()
    return out, pos, p0


def lq(name, axis, ang):
    """rotation about an armature-space axis (as seen in the rest pose), as a local quaternion"""
    return Quaternion(RR[name].transposed() @ axis, ang)


SH = 0.5 * (REST["fore_upper.L"].translation + REST["fore_upper.R"].translation) - REST["pelvis"].translation


BODY = {}


def body_pose(f):
    """pelvis + horse spine for frame index f (cached): quaternions, locations, pose matrices, pitch, roll"""
    f %= N
    if f in BODY:
        return BODY[f]
    t = f / N
    q, loc = {}, {}
    zp = -DH + AH * math.cos(2 * TAU * (t - TH))
    zsh = -DS + AS * math.cos(2 * TAU * (t - TS))
    pitch = math.asin((zsh - zp) / SH.y)
    sway = -AX * math.cos(TAU * (t - 0.96))
    roll = AR * math.cos(TAU * (t - 0.84))
    yaw = -AW * math.cos(TAU * t)
    Q = Matrix.Rotation(yaw, 3, 'Z') @ Matrix.Rotation(roll, 3, 'Y') @ Matrix.Rotation(pitch, 3, 'X')
    Rp = RR["pelvis"]
    q["pelvis"] = (Rp.transposed() @ Q @ Rp).to_quaternion()
    loc["pelvis"] = Rp.transposed() @ Vector((sway, 0.0, zp))
    q["spine1"] = lq("spine1", Z, -0.5 * yaw)
    q["spine2"] = lq("spine2", Z, -0.5 * yaw) @ lq("spine2", Y, -0.6 * roll)
    pose = {}
    for n in ("pelvis", "spine1", "spine2", "spine3"):
        B = q[n].to_matrix().to_4x4() if n in q else Matrix.Identity(4)
        if n in loc:
            B = Matrix.Translation(loc[n]) @ B
        pose[n] = (pose[PAR[n]] @ REL[n] if PAR[n] else REST[n]) @ B
    BODY[f] = (q, loc, pose, pitch, roll)
    return BODY[f]


def leg_at(L, f, psi_u=None):
    pose = body_pose(f)[2]
    par = PAR[L["ch"][0]]
    H = (pose[par] @ REL[L["ch"][0]]).translation
    F, ah, s, u = foot_target(L, f)
    out, pos, p0 = solve_leg(L, H, F, ah, s, pose[par].to_3x3(), psi_u)
    return out, (pos - F).length, p0, u


# fore legs: angle of the upper bone at the ends of the flat stance (value and slope per unit of u)
for L in LEGS.values():
    if L["pre"] == "fore":
        fa = L["k0"] + ST - NB
        a0, a1 = leg_at(L, fa - 1)[2], leg_at(L, fa)[2]
        b0, b1 = leg_at(L, L["k0"])[2], leg_at(L, L["k0"] + 1)[2]
        L["herm"] = (a1, (a1 - a0) * WIN, b0, (b1 - b0) * WIN)


def psi_upper(L, u):
    p0, m0, p1, m1 = L["herm"]
    u2, u3 = u * u, u * u * u
    return p0 * (2 * u3 - 3 * u2 + 1) + m0 * (u3 - 2 * u2 + u) + p1 * (3 * u2 - 2 * u3) + m1 * (u3 - u2) + \
        ELB * math.sin(math.pi * u) ** 2


def frame_pose(f):
    t = f / N
    bq, bloc, pose, pitch, roll = body_pose(f)
    q, loc = dict(bq), dict(bloc)
    # ---- legs
    err = 0.0
    for L in LEGS.values():
        u = foot_target(L, f)[3]
        psi = psi_upper(L, u) if (L["pre"] == "fore" and u > 0.0) else None
        out, e, p0, u = leg_at(L, f, psi)
        q.update(out)
        err = max(err, e)
    # ---- human torso, head, arms, tail
    tw = -rad(3.0) * math.cos(TAU * (t - 0.75))
    q["torso1"] = lq("torso1", X, -0.85 * pitch + rad(1.0) * math.sin(2 * TAU * (t - TS))) @ lq("torso1", Y, 0.6 * roll)
    q["torso2"] = lq("torso2", Z, tw)
    q["torso3"] = lq("torso3", Z, tw)
    q["neck1"] = lq("neck1", Z, -tw) @ lq("neck1", X, rad(1.5) * math.sin(2 * TAU * (t - TS - 0.10)))
    q["head"] = lq("head", Z, -tw) @ lq("head", X, rad(1.0) * math.sin(2 * TAU * (t - TS - 0.18)))
    for sd, ph, sg in (("L", 0.75, 1.0), ("R", 0.25, -1.0)):
        c = math.cos(TAU * (t - ph))
        u, lo, h = "arm_upper." + sd, "arm_lower." + sd, "hand." + sd
        q[u] = lq(u, X, -rad(11) * c + rad(2)) @ lq(u, Y, sg * rad(6))
        q[lo] = lq(lo, X, -rad(14) - rad(7) * math.cos(TAU * (t - ph - 0.07)))
        q[h] = lq(h, X, -rad(6) - rad(3) * math.cos(TAU * (t - ph - 0.14)))
    for i in range(1, 5):
        n = "tail%d" % i
        q[n] = lq(n, Z, rad(3 + 1.5 * i) * math.sin(TAU * (t - 0.10 * i))) @ \
            lq(n, X, rad(2.0 + 0.5 * i) * math.sin(2 * TAU * (t - TH - 0.07 * i)))
    return q, loc, err


# ------------------------------------------------------------------ build the action
frames = [frame_pose(f) for f in range(N)]
frames.append(frames[0])            # frame 1+N == frame 1
ik_err = max(fr[2] for fr in frames)
print("walk: speed %.4f m/s, max IK error %.6f m" % (V, ik_err))

old = bpy.data.actions.get(ACTION)
if old:
    bpy.data.actions.remove(old)
act = bpy.data.actions.new(ACTION)
act.id_root = 'OBJECT'


def add_curve(bone, prop, idx, vals):
    fc = act.fcurves.new('pose.bones["%s"].%s' % (bone, prop), index=idx, action_group=bone)
    fc.keyframe_points.add(len(vals))
    flat = []
    for i, v in enumerate(vals):
        flat += [float(i + 1), v]
    fc.keyframe_points.foreach_set("co", flat)
    for kp in fc.keyframe_points:
        kp.interpolation = 'LINEAR'
    fc.update()


for bone in frames[0][0]:
    rig.pose.bones[bone].rotation_mode = 'QUATERNION'
    qs = []
    for fr in frames:
        qq = fr[0][bone].normalized()
        if qq.w < 0.0:
            qq.negate()
        qs.append(qq)
    for i in range(4):
        add_curve(bone, "rotation_quaternion", i, [qq[i] for qq in qs])
for bone in frames[0][1]:
    for i in range(3):
        add_curve(bone, "location", i, [fr[1][bone][i] for fr in frames])

act.use_frame_range = True
act.frame_start = 1
act.frame_end = 1 + N
act.use_cyclic = True
act["speed_mps"] = V
act.use_fake_user = True
if rig.animation_data is None:
    rig.animation_data_create()
rig.animation_data.action = act
sc = bpy.context.scene
sc.render.fps = FPS
sc.render.fps_base = 1.0
sc.frame_start = 1
sc.frame_end = N
sc.frame_set(1)
