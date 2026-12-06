"""Run cycle for criatura-5 (brute gorilla, knuckle-walker): a transverse gallop.

    blender -b rig.blend -P anim_script.py

Footfall order per cycle: hind-left, hind-right, fore-left (knuckles), fore-right, short gathered flight.
Every planted foot / knuckle is locked to the ground (in armature space it slides back at exactly SPEED, so with
the harness moving the object forward at SPEED it stands still). Legs and arms are solved with an analytic
two-bone IK; everything is written as plain pose-bone keyframes on every frame (no constraints, no drivers).
"""
import bpy
import math
from mathutils import Matrix, Vector, Quaternion

ACTION = "run"
FPS = 24
N = 16                      # frames per cycle (frame 1 + N == frame 1)
SPEED = 3.4                 # m/s -> stride = SPEED * N / FPS
CYCLE_T = N / FPS
TAU = 2.0 * math.pi

# body motion
DROP = 0.11                 # crouch of the running posture (m)
BOB = 0.04                  # pelvis bob amplitude (m), lowest at BOB_LOW (hind landing), highest half a cycle later
BOB_LOW = 0.06
PITCH = math.radians(5.5)   # nose-up amplitude, nose-up peak at PITCH_UP (gathered flight), nose-down on the hands
PITCH_UP = 0.0
SPINE_FLEX = math.radians(1.5)
ROLL = math.radians(1.5)
YAW = math.radians(1.5)
REACH = 0.95                # limbs never straighter than this fraction of their length
CLAV = 0.04                 # shoulder protraction / retraction (m)
TUCK = 0.03                 # swing limbs tuck inwards (m)
CLEAR = 0.002               # lowest sole / knuckle vertex height while planted (m)

# limbs: td / duty in frames; centre = stance centre of the ankle / wrist relative to hip / shoulder (y, m);
# tilt = planted heel / wrist raised about the ball / knuckles so the contact patch is rigid with the locked bones;
# rot = extra heel-off / wrist-flex in the swing, peaking at rot_up, back to the planted tilt at rot_end;
# curl = toe / finger flexion in the swing (world rotation about their joint)
LIMBS = [
    dict(key="LH", kind="leg", side=1, upper="thigh.L", lower="shin.L", end="foot.L", tip="toe.L",
         td=0, duty=5, lift=0.20, centre=0.07, tilt=math.radians(10), rot=math.radians(45), rot_up=0.30,
         rot_end=0.75, curl=math.radians(10), pole=(0.15, -1.0, 0.0)),
    dict(key="RH", kind="leg", side=-1, upper="thigh.R", lower="shin.R", end="foot.R", tip="toe.R",
         td=2, duty=5, lift=0.20, centre=0.07, tilt=math.radians(10), rot=math.radians(45), rot_up=0.30,
         rot_end=0.75, curl=math.radians(10), pole=(-0.15, -1.0, 0.0)),
    dict(key="LF", kind="arm", side=1, clav="clavicle.L", upper="upper_arm.L", lower="forearm.L", end="hand.L",
         tip="fingers.L", td=6, duty=6, lift=0.22, centre=-0.11, tilt=math.radians(10), rot=math.radians(50),
         rot_up=0.35, rot_end=0.85, curl=math.radians(15), pole=(0.5, 1.0, 0.0)),
    dict(key="RF", kind="arm", side=-1, clav="clavicle.R", upper="upper_arm.R", lower="forearm.R", end="hand.R",
         tip="fingers.R", td=8, duty=6, lift=0.22, centre=-0.11, tilt=math.radians(10), rot=math.radians(50),
         rot_up=0.35, rot_end=0.85, curl=math.radians(15), pole=(-0.5, 1.0, 0.0)),
]
LIFT_PEAK = 0.45            # swing height peaks at this fraction of the swing
HOLD = 0.06                 # the lifting foot / hand keeps its ground spot for this fraction of the swing

scene = bpy.context.scene
scene.render.fps = FPS
rig = bpy.data.objects["rig"]
arm = rig.data
REST = {b.name: b.matrix_local.copy() for b in arm.bones}
RINV = {n: m.inverted() for n, m in REST.items()}
HEAD = {b.name: b.head_local.copy() for b in arm.bones}
TAIL = {b.name: b.tail_local.copy() for b in arm.bones}
BLEN = {b.name: b.length for b in arm.bones}
PARENT = {b.name: (b.parent.name if b.parent else None) for b in arm.bones}


def clamp(x, a=0.0, b=1.0):
    return max(a, min(b, x))


def smoothstep(u):
    u = clamp(u)
    return u * u * (3.0 - 2.0 * u)


def ease(u):
    """0 -> 1 with zero slope at both ends."""
    return 0.5 - 0.5 * math.cos(math.pi * clamp(u))


def rise_fall(u, up, end):
    """0 at u=0, 1 at u=up, 0 again from u=end on; zero slope at every joint."""
    if u <= up:
        return ease(u / up)
    return 1.0 - ease((u - up) / (end - up))


def about(R, p):
    """4x4 rotation R (3x3 or quaternion) about point p."""
    if isinstance(R, Quaternion):
        R = R.to_matrix()
    return Matrix.Translation(p) @ R.to_4x4() @ Matrix.Translation(-p)


def rx4(a):
    return Matrix.Rotation(a, 4, "X")


def ydir(M):
    return M.col[1].xyz.normalized()


def head(M):
    return M.to_translation()


def follow(name, P):
    """Pose matrix of `name` with identity basis, given the parent's pose matrix in P."""
    p = PARENT[name]
    return P[p] @ RINV[p] @ REST[name]


def aim(M, new_dir):
    q = ydir(M).rotation_difference(new_dir.normalized())
    return about(q, head(M)) @ M


def two_bone(H, A, L1, L2, pole):
    dv = A - H
    d = dv.length
    lo, hi = abs(L1 - L2) + 1e-4, (L1 + L2) * 0.9995
    dc = min(max(d, lo), hi)
    u = dv / d
    a = (L1 * L1 - L2 * L2 + dc * dc) / (2.0 * dc)
    h = math.sqrt(max(L1 * L1 - a * a, 0.0))
    p = pole - u * pole.dot(u)
    p.normalize()
    return H + u * a + p * h, H + u * dc, d / (L1 + L2)


def dominant_verts():
    body = bpy.data.objects["body"]
    gname = {g.index: g.name for g in body.vertex_groups}
    out = {}
    for v in body.data.vertices:
        if len(v.groups):
            best = max(v.groups, key=lambda g: g.weight)
            out.setdefault(gname[best.group], []).append(body.matrix_world @ v.co)
    return out


DOM = dominant_verts()
for L in LIMBS:
    L["tdf"] = L["td"] / N
    L["dutyf"] = L["duty"] / N
    L["C0"] = TAIL[L["end"]].copy()                     # pivot: ball of the foot / knuckle joint
    L["SL"] = SPEED * L["dutyf"] * CYCLE_T               # stance sweep length (armature space)
    back = HEAD[L["end"]].y - L["C0"].y                  # ankle / wrist lies this much behind the pivot
    L["Cc"] = HEAD[L["upper"]].y + L["centre"] - back    # pivot y at mid-stance
    # height of the pivot while planted: lowest vertex of the tilted foot / hand at CLEAR
    Rt = Matrix.Rotation(L["tilt"], 3, "X")
    low = [(L["C0"] + Rt @ (p - L["C0"])).z for p in DOM.get(L["end"], [])]
    low += [p.z for p in DOM.get(L["tip"], [])]
    L["Cz"] = L["C0"].z + CLEAR - min(low)


def limb_phase(L, phi):
    s = (phi - L["tdf"]) % 1.0
    if s <= L["dutyf"] + 1e-9:
        return True, s
    return False, (s - L["dutyf"]) / (1.0 - L["dutyf"])


def limb_end(L, phi):
    """World transforms of the foot/hand unit and of the toe/fingers, both pivoting about the ball/knuckle."""
    C0 = L["C0"]
    stance, s = limb_phase(L, phi)
    if stance:
        C = Vector((C0.x, L["Cc"] - L["SL"] / 2 + SPEED * CYCLE_T * s, L["Cz"]))
        rot, rot_tip = L["tilt"], 0.0
    else:
        u = s
        d = L["dutyf"]
        prog = smoothstep((u - HOLD) / (1.0 - HOLD))
        y = L["Cc"] + L["SL"] / 2 - SPEED * CYCLE_T * prog + SPEED * CYCLE_T * (1.0 - d) * u
        x = C0.x - L["side"] * TUCK * ease(2.0 * u if u < 0.5 else 2.0 - 2.0 * u)
        z = L["Cz"] + L["lift"] * rise_fall(u, LIFT_PEAK, 1.0)
        C = Vector((x, y, z))
        k = rise_fall(u, L["rot_up"], L["rot_end"])
        rot = L["tilt"] + L["rot"] * k
        rot_tip = L["curl"] * k
    W = Matrix.Translation(C) @ Matrix.Rotation(rot, 4, "X") @ Matrix.Translation(-C0)
    Wt = Matrix.Translation(C) @ Matrix.Rotation(rot_tip, 4, "X") @ Matrix.Translation(-C0)
    return W, Wt


def clav_offset(L, phi):
    stance, s = limb_phase(L, phi)
    if stance:
        return -CLAV * math.cos(math.pi * s / L["dutyf"])
    return CLAV * math.cos(math.pi * s)


def elev(v):
    return math.atan2(v.z, math.hypot(v.x, v.y))


def pose(phi, extra):
    P = {}
    pu = PITCH * math.cos(TAU * (phi - PITCH_UP))
    bob = -BOB * math.cos(TAU * (phi - BOB_LOW))
    roll = ROLL * math.sin(TAU * (phi - 0.05))
    yaw = YAW * math.sin(TAU * (phi - 0.05))
    R = Matrix.Rotation(yaw, 3, "Z") @ Matrix.Rotation(roll, 3, "Y") @ Matrix.Rotation(-pu, 3, "X")
    W = Matrix.Translation((0.0, 0.0, -DROP + bob - extra)) @ about(R, HEAD["root"])
    P["root"] = W @ REST["root"]
    fl = SPINE_FLEX * math.cos(TAU * (phi - PITCH_UP))
    for b, k in (("spine_1", 1.0), ("spine_2", 1.0), ("spine_3", 0.7), ("spine_4", 0.3)):
        P[b] = follow(b, P) @ rx4(fl * k)
    dp = elev(ydir(P["spine_4"])) - elev(ydir(REST["spine_4"]))
    P["neck"] = follow("neck", P) @ rx4(0.45 * dp)
    P["head"] = follow("head", P) @ rx4(0.45 * dp + 0.02 * math.sin(TAU * (phi - 0.6)))
    Rchest = P["spine_4"].to_3x3() @ REST["spine_4"].to_3x3().inverted()
    info = {}
    for L in LIMBS:
        if L["kind"] == "arm":
            Mc = follow(L["clav"], P)
            hd = head(Mc)
            tl = hd + ydir(Mc) * BLEN[L["clav"]]
            P[L["clav"]] = aim(Mc, tl + Vector((0.0, clav_offset(L, phi), 0.0)) - hd)
            pole = Rchest @ Vector(L["pole"]).normalized()
        else:
            pole = R @ Vector(L["pole"]).normalized()
        Wend, Wtip = limb_end(L, phi)
        A = Wend @ HEAD[L["end"]]
        Mu = follow(L["upper"], P)
        H = head(Mu)
        L1, L2 = BLEN[L["upper"]], BLEN[L["lower"]]
        K, E, ratio = two_bone(H, A, L1, L2, pole)
        P[L["upper"]] = aim(Mu, K - H)
        Ml = follow(L["lower"], P)
        P[L["lower"]] = aim(Ml, E - head(Ml))
        P[L["end"]] = Wend @ REST[L["end"]]
        P[L["tip"]] = Wtip @ REST[L["tip"]]
        info[L["key"]] = dict(H=H, A=A, ratio=ratio, gap=(E - A).length)
    return P, info


def drop_needed(phi):
    _, info = pose(phi, 0.0)
    need = 0.0
    for L in LIMBS:
        H, A = info[L["key"]]["H"], info[L["key"]]["A"]
        Rm = REACH * (BLEN[L["upper"]] + BLEN[L["lower"]])
        hd2 = (H.x - A.x) ** 2 + (H.y - A.y) ** 2
        n = (H.z - A.z) - math.sqrt(max(Rm * Rm - hd2, 0.0))
        need = max(need, n)
    return need


def basis(name, P):
    p = PARENT[name]
    if p is None:
        return RINV[name] @ P[name]
    return RINV[name] @ REST[p] @ P[p].inverted() @ P[name]


def build():
    """Solve every frame of the cycle and key it (frame 1 + N repeats frame 1)."""
    req = [drop_needed(k / N) for k in range(N)]
    # safety net: if a limb would over-extend anywhere, crouch the whole cycle by that much (constant, no pops)
    extra = [max(0.0, max(req))] * N
    poses = [pose(k / N, extra[k]) for k in range(N)]
    for f in range(1, N + 2):
        P = poses[(f - 1) % N][0]
        for pb in rig.pose.bones:
            loc, q, _ = basis(pb.name, P).decompose()
            if q.w < 0.0:
                q = Quaternion((-q.w, -q.x, -q.y, -q.z))
            pb.location = loc
            pb.rotation_quaternion = q
            pb.scale = (1.0, 1.0, 1.0)
            for path in ("location", "rotation_quaternion", "scale"):
                pb.keyframe_insert(path, frame=f, group=pb.name)
    return req, extra, poses


def planted_lows():
    """Lowest deformed vertex of each limb (shin/forearm + foot/hand) over its planted frames."""
    import numpy as np
    body = bpy.data.objects["body"]
    gname = {g.index: g.name for g in body.vertex_groups}
    dn = np.array([gname[max(v.groups, key=lambda g: g.weight).group] if len(v.groups) else ""
                   for v in body.data.vertices])
    masks = {L["key"]: np.isin(dn, [L["lower"], L["end"], L["tip"]]) for L in LIMBS}
    lows = {L["key"]: 1e9 for L in LIMBS}
    nv = len(body.data.vertices)
    for i in range(N):
        scene.frame_set(i + 1)
        ob = body.evaluated_get(bpy.context.evaluated_depsgraph_get())
        me = ob.to_mesh()
        co = np.empty(nv * 3)
        me.vertices.foreach_get("co", co)
        ob.to_mesh_clear()
        z = co.reshape(-1, 3)[:, 2]
        for L in LIMBS:
            if limb_phase(L, i / N)[0]:
                lows[L["key"]] = min(lows[L["key"]], float(z[masks[L["key"]]].min()))
    return lows


# ---- write the action -------------------------------------------------------------------------------------
old = bpy.data.actions.get(ACTION)
if old is not None:
    bpy.data.actions.remove(old)
act = bpy.data.actions.new(ACTION)
if rig.animation_data is None:
    rig.animation_data_create()
rig.animation_data.action = act
for pb in rig.pose.bones:
    pb.rotation_mode = "QUATERNION"

build()
# calibrate: planted feet / knuckles rest exactly CLEAR above the ground on the deformed mesh, then re-key
lows0 = planted_lows()
for L in LIMBS:
    L["Cz"] += CLEAR - lows0[L["key"]]
build()

act.use_frame_range = True
act.frame_start = 1
act.frame_end = 1 + N
act["speed_mps"] = SPEED
scene.frame_start = 1
scene.frame_end = N
scene.frame_set(1)
