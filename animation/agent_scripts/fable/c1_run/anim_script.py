# Run cycle for the hexapod "criatura-1": alternating tripods, in place, baked to pose-bone keyframes.
# Usage: blender -b rig.blend -P anim_script.py
# All kinematics are solved here in plain Python (own leg IK), so the result is keyframes only: no constraints.
import math
import json
import os

try:
    import bpy
except ImportError:  # dry run outside Blender (numbers only), reads rig_info.json
    bpy = None

ACTION = "run"
FPS = 24
N = 12                      # cycle length in frames (two tripod steps of 6 frames)
SPEED = 2.0                 # m/s, declared stride speed
DS = SPEED / FPS            # ground travel per frame
CROUCH = 0.17               # the run is carried lower than the rest stance
BOB = 0.020                 # vertical bounce, lowest at mid-stance of each tripod
LEAN = math.radians(3.5)    # forward lean (nose down)
LIFT = [0.070, 0.115, 0.140, 0.140, 0.115, 0.070]   # toe height over the plant height on the 6 airborne frames
GROUND_EPS = 0.002
TARSUS_FOLD = 0.5           # share of the flexion taken by the tarsus (zig-zag fold)
K0 = 3                      # frame 1 is the middle of the stance of tripod A

# stride centre of every toe tip (armature space x, y) and tripod offset in frames
LEGS = {
    "front.L": dict(x=0.250, y=-0.500, off=0),
    "mid.R": dict(x=-0.365, y=-0.030, off=0),
    "back.L": dict(x=0.330, y=0.500, off=0),
    "front.R": dict(x=-0.235, y=-0.560, off=6),
    "mid.L": dict(x=0.375, y=-0.060, off=6),
    "back.R": dict(x=-0.350, y=0.460, off=6),
}
LEG_PARENT = {"front": "prothorax", "mid": "thorax", "back": "metathorax"}


# ----------------------------------------------------------------------------- small linear algebra
def vadd(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def vsub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def vmul(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def norm(a): return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return (a[0] / n, a[1] / n, a[2] / n)


I3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def mm(A, B):
    return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def mv(A, v):
    return tuple(A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2] for i in range(3))


def mt(A):
    return tuple(tuple(A[j][i] for j in range(3)) for i in range(3))


def rot(axis, ang):
    x, y, z = unit(axis)
    c, s = math.cos(ang), math.sin(ang)
    C = 1.0 - c
    return ((c + x * x * C, x * y * C - z * s, x * z * C + y * s),
            (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
            (z * x * C - y * s, z * y * C + x * s, c + z * z * C))


def rx(a): return rot((1, 0, 0), a)
def ry(a): return rot((0, 1, 0), a)
def rz(a): return rot((0, 0, 1), a)


def rot_between(a, b):
    a, b = unit(a), unit(b)
    v = cross(a, b)
    s = norm(v)
    if s < 1e-9:
        return I3
    return rot(v, math.atan2(s, dot(a, b)))


def quat(R):
    t = R[0][0] + R[1][1] + R[2][2]
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        q = (0.25 * s, (R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s)
    elif R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        s = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2.0
        q = ((R[2][1] - R[1][2]) / s, 0.25 * s, (R[0][1] + R[1][0]) / s, (R[0][2] + R[2][0]) / s)
    elif R[1][1] > R[2][2]:
        s = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2.0
        q = ((R[0][2] - R[2][0]) / s, (R[0][1] + R[1][0]) / s, 0.25 * s, (R[1][2] + R[2][1]) / s)
    else:
        s = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2.0
        q = ((R[1][0] - R[0][1]) / s, (R[0][2] + R[2][0]) / s, (R[1][2] + R[2][1]) / s, 0.25 * s)
    n = math.sqrt(sum(c * c for c in q))
    if q[0] < 0.0:
        n = -n
    return tuple(c / n for c in q)


def deg(a): return math.radians(a)


# ----------------------------------------------------------------------------- rest data
def rest_from_bpy():
    rig = bpy.data.objects["rig"]
    rest, order = {}, []
    for b in rig.data.bones:   # parents always come before children in this collection
        m = b.matrix_local
        rest[b.name] = dict(parent=b.parent.name if b.parent else None, head=tuple(b.head_local),
                            tail=tuple(b.tail_local), R=tuple(tuple(m[i][j] for j in range(3)) for i in range(3)))
        order.append(b.name)
    ballmin = {}
    try:
        body = bpy.data.objects["body"]
        mw = body.matrix_world
        gi = {g.index: g.name for g in body.vertex_groups if g.name.startswith("foot_")}
        for v in body.data.vertices:
            for ge in v.groups:
                if ge.group in gi and ge.weight > 0.5:
                    z = (mw @ v.co).z
                    n = gi[ge.group]
                    ballmin[n] = min(ballmin.get(n, 1e9), z)
    except Exception as e:
        print("ballmin failed:", e)
    return rest, order, ballmin


def rest_from_json(path):
    d = json.load(open(path))
    rest, order = {}, []
    for b in d["bones"]:
        x = unit(b["x"])
        y = unit(vsub(b["tail"], b["head"]))
        z = unit(cross(x, y))
        x = cross(y, z)
        rest[b["name"]] = dict(parent=b["parent"], head=tuple(b["head"]), tail=tuple(b["tail"]),
                               R=((x[0], y[0], z[0]), (x[1], y[1], z[1]), (x[2], y[2], z[2])))
        order.append(b["name"])
    ballmin = {k: v["minz"] for k, v in d["mesh"]["groups"].items() if k.startswith("foot_")}
    return rest, order, ballmin


# ----------------------------------------------------------------------------- leg model + IK
class Leg:
    def __init__(self, rest, key, ballmin):
        pos, side = key.split(".")
        self.key = key
        self.names = ["%s_%s.%s" % (b, pos, side) for b in ("coxa", "femur", "tibia", "tarsus", "foot", "toe")]
        self.parent = LEG_PARENT[pos]
        self.p = [rest[n]["head"] for n in self.names] + [rest[self.names[-1]]["tail"]]
        p = self.p
        self.n = unit(cross(vsub(p[2], p[1]), vsub(p[3], p[2])))   # knee axis
        self.foot_off = vsub(p[6], p[4])                           # foot head -> toe tip, kept world-fixed
        self.plant_z = p[6][2] - ballmin.get(self.names[4], 0.0) + GROUND_EPS
        # distance table hip -> tarsus tip against flexion
        self.a_ext, dmax = 0.0, -1.0
        a = -0.6
        while a <= 0.3:
            d = norm(self.shape(a))
            if d > dmax:
                dmax, self.a_ext = d, a
            a += 0.005
        self.d_max = dmax
        self.a_hi = 1.45
        self.d_min = norm(self.shape(self.a_hi))

    def shape(self, a):
        """End vector hip -> tarsus tip of the leg flexed by a (femur lifts, tibia folds back, tarsus folds out)."""
        p, n = self.p, self.n
        q = vsub(p[1], p[0])
        q = vadd(q, mv(rot(n, -a), vsub(p[2], p[1])))
        q = vadd(q, mv(rot(n, a), vsub(p[3], p[2])))
        q = vadd(q, mv(rot(n, -TARSUS_FOLD * a), vsub(p[4], p[3])))
        return q

    def solve(self, Qpar, hip, toe):
        """World delta rotations for coxa, femur, tibia, tarsus, foot, toe so that the toe tip sits on `toe`."""
        target = vsub(toe, self.foot_off)
        v = mv(mt(Qpar), vsub(target, hip))
        dist = norm(v)
        clamped = 0.0
        if dist > self.d_max:
            clamped = dist - self.d_max
            dist = self.d_max
        if dist < self.d_min:
            clamped = dist - self.d_min
            dist = self.d_min
        lo, hi = self.a_ext, self.a_hi
        for _ in range(48):
            mid = 0.5 * (lo + hi)
            if norm(self.shape(mid)) > dist:
                lo = mid
            else:
                hi = mid
        a = 0.5 * (lo + hi)
        aim = rot_between(self.shape(a), v)
        Qc = mm(Qpar, aim)
        Qs = [Qc, mm(Qc, rot(self.n, -a)), mm(Qc, rot(self.n, a)), mm(Qc, rot(self.n, -TARSUS_FOLD * a)), I3, I3]
        return Qs, a, clamped


# ----------------------------------------------------------------------------- the motion
def swing_ease(u):
    return u - 0.35 * math.sin(2.0 * math.pi * u) / (2.0 * math.pi)


def toe_target(leg, cfg, k):
    kk = (k + K0 - cfg["off"]) % N
    if kk <= 5:                                   # planted: moves back with the ground
        return (cfg["x"], cfg["y"] + (kk - 2.5) * DS, leg.plant_z), True
    j = kk - 6                                    # airborne; first and last airborne frame stay over the footprint
    y0, y1 = cfg["y"] + 3.5 * DS, cfg["y"] - 3.5 * DS
    u = j / 5.0
    side = 1.0 if cfg["x"] > 0 else -1.0
    x = cfg["x"] + side * 0.025 * math.sin(math.pi * u) ** 2
    return (x, y0 + (y1 - y0) * swing_ease(u), leg.plant_z + LIFT[j]), False


def body_pose(k):
    """Local delta rotations (armature axes, relative to the parent) of the non-leg bones + root offset."""
    ph = (k + K0 + 0.5) / N                 # tripod A stance = [0, .5), tripod B = [.5, 1)
    w1, w2 = 2.0 * math.pi * ph, 4.0 * math.pi * ph
    L = {}
    pitch_o = deg(1.1) * math.sin(w2 + 0.6)
    roll_o = -deg(1.8) * math.sin(w1)
    yaw_o = deg(2.2) * math.cos(w1 - 0.3)
    L["thorax"] = mm(rz(yaw_o), mm(ry(roll_o), rx(LEAN + pitch_o)))
    d = (0.008 * math.sin(w1), 0.0, -CROUCH + BOB * math.cos(w2))
    # head end: looks ahead, damps the thorax motion
    L["prothorax"] = mm(rz(-0.25 * yaw_o), rx(-deg(0.8) - 0.3 * pitch_o))
    L["neck"] = mm(rz(-0.3 * yaw_o), mm(ry(-0.3 * roll_o), rx(-deg(2.0) - 0.4 * pitch_o + deg(0.8) * math.sin(w2 - 0.9))))
    L["head"] = mm(rz(-0.3 * yaw_o), mm(ry(-0.4 * roll_o), rx(-deg(2.5) - 0.3 * pitch_o + deg(1.0) * math.sin(w2 - 1.5))))
    # abdomen: bounces and wags behind the thorax with increasing lag
    L["metathorax"] = mm(rz(-deg(1.0) * math.cos(w1 - 0.8)), rx(deg(0.8) * math.sin(w2 - 0.4)))
    for i in range(1, 5):
        L["abdomen_%d" % i] = mm(rz(-deg(1.9) * math.cos(w1 - 0.8 - 0.45 * i)),
                                 rx(deg(-0.6) + deg(1.6 + 0.5 * i) * math.sin(w2 - 0.5 - 0.55 * i)))
    for side, sg, lag in (("L", 1.0, 0.0), ("R", -1.0, 0.35)):
        for i in range(1, 7):          # antennae swept back by the speed, whipping with the bounce
            sweep = -deg(3.0 + 0.6 * i)
            whip = deg(1.2 + 0.75 * i) * math.sin(w2 - 1.0 - 0.6 * i - lag)
            sway = deg(0.8 + 0.3 * i) * math.sin(w1 - 0.6 - 0.45 * i - lag)
            L["antenna_%d.%s" % (i, side)] = mm(ry(sway), rx(sweep + whip))
        op = deg(5.0) + deg(4.0) * math.sin(w2 + 0.4 + lag)
        L["mandible_1.%s" % side] = rz(sg * op)
        L["mandible_2.%s" % side] = rz(sg * 0.5 * op)
    return L, d


def build(rest, order, ballmin):
    legs = {k: Leg(rest, k, ballmin) for k in LEGS}
    leg_of = {}
    for lg in legs.values():
        for i, n in enumerate(lg.names):
            leg_of[n] = (lg, i)
    frames, report = [], []
    for k in range(N):
        L, d = body_pose(k)
        Q, head, tail = {}, {}, {}
        solved, info = {}, {}
        for name in order:
            b = rest[name]
            par = b["parent"]
            if par is None:
                head[name] = vadd(b["head"], d)
                Qp = I3
            else:
                head[name] = vadd(head[par], mv(Q[par], vsub(b["head"], rest[par]["head"])))
                Qp = Q[par]
            if name in leg_of:
                lg, i = leg_of[name]
                if i == 0:
                    toe, planted = toe_target(lg, LEGS[lg.key], k)
                    Qs, a, cl = lg.solve(Qp, head[name], toe)
                    solved[lg.key] = Qs
                    info[lg.key] = dict(toe=toe, planted=planted, a=a, clamp=cl)
                Q[name] = solved[lg.key][i]
            else:
                Q[name] = mm(Qp, L.get(name, I3))
            tail[name] = vadd(head[name], mv(Q[name], vsub(b["tail"], b["head"])))
        pose = {}
        for name in order:
            b = rest[name]
            R = b["R"]
            Qp = Q[b["parent"]] if b["parent"] else I3
            pose[name] = quat(mm(mt(R), mm(mt(Qp), mm(Q[name], R))))
        root = order[0]
        loc = mv(mt(rest[root]["R"]), d)
        frames.append(dict(pose=pose, loc=loc, head=head, tail=tail, info=info))
        for key, lg in legs.items():
            err = norm(vsub(tail[lg.names[5]], info[key]["toe"]))
            report.append((k, key, info[key]["planted"], info[key]["a"], info[key]["clamp"], err))
    return legs, frames, report


def print_report(legs, frames, report):
    worst = max(r[5] for r in report)
    clamps = [(r[0], r[1], round(r[4], 4)) for r in report if abs(r[4]) > 1e-9]
    print("[run] N=%d speed=%.3f m/s step=%.3f m  max IK error %.5f m  clamped: %s" % (N, SPEED, 6 * DS, worst, clamps or "none"))
    for key in LEGS:
        al = [math.degrees(r[3]) for r in report if r[1] == key]
        print("[run] %-8s flex %.0f..%.0f deg (ext limit %.0f)  dmax %.3f" % (
            key, min(al), max(al), math.degrees(legs[key].a_ext), legs[key].d_max))


# ----------------------------------------------------------------------------- Blender side
def apply(order, frames):
    rig = bpy.data.objects["rig"]
    scene = bpy.context.scene
    scene.render.fps = FPS
    scene.render.fps_base = 1.0
    old = bpy.data.actions.get(ACTION)
    if old is not None:
        bpy.data.actions.remove(old)
    act = bpy.data.actions.new(ACTION)
    if rig.animation_data is None:
        rig.animation_data_create()
    rig.animation_data.action = act
    seq = frames + [frames[0]]                       # frame 1 + N repeats frame 1 exactly
    fr = [1 + i for i in range(len(seq))]

    def curve(path, idx, vals, group):
        fc = act.fcurves.new(path, index=idx, action_group=group)
        fc.keyframe_points.add(len(vals))
        for kp, f, v in zip(fc.keyframe_points, fr, vals):
            kp.co = (f, v)
            kp.interpolation = 'LINEAR'
        fc.update()

    for name in order:
        pb = rig.pose.bones[name]
        pb.rotation_mode = 'QUATERNION'
        path = 'pose.bones["%s"].rotation_quaternion' % name
        for i in range(4):
            curve(path, i, [f["pose"][name][i] for f in seq], name)
    root = order[0]
    for i in range(3):
        curve('pose.bones["%s"].location' % root, i, [f["loc"][i] for f in seq], root)
    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    act["speed_mps"] = float(SPEED)
    scene.frame_start = 1
    scene.frame_end = N
    scene.frame_set(1)
    return act


def blender_check(legs, frames):
    """Compare the evaluated rig against the plain-Python solution; report the lowest skin point per frame."""
    rig = bpy.data.objects["rig"]
    body = bpy.data.objects["body"]
    scene = bpy.context.scene
    lines = []
    worst = 0.0
    for k in range(N + 1):
        scene.frame_set(1 + k)
        dg = bpy.context.evaluated_depsgraph_get()
        f = frames[k % N]
        for key, lg in legs.items():
            t = rig.pose.bones[lg.names[5]].tail
            worst = max(worst, norm(vsub(tuple(t), f["tail"][lg.names[5]])))
        ob = body.evaluated_get(dg)
        me = ob.to_mesh()
        mw = ob.matrix_world
        zmin = min((mw @ v.co).z for v in me.vertices)
        ob.to_mesh_clear()
        lines.append("f%02d skin zmin %.4f" % (1 + k, zmin))
    scene.frame_set(1)
    print("[run] evaluated toe tips vs solver: max diff %.5f m" % worst)
    print("[run] " + " | ".join(lines))


def main():
    if bpy is not None:
        rest, order, ballmin = rest_from_bpy()
    else:
        rest, order, ballmin = rest_from_json(os.path.join(os.path.dirname(os.path.abspath(__file__)), "rig_info.json"))
    legs, frames, report = build(rest, order, ballmin)
    print_report(legs, frames, report)
    if bpy is not None:
        apply(order, frames)
        try:
            blender_check(legs, frames)
        except Exception as e:
            print("[run] check skipped:", e)
    return rest, order, legs, frames, report


if __name__ == "__main__":
    RESULT = main()
