"""Centaur walk cycle: lateral-sequence 4-beat walk, in place, baked to keyframes.

Legs are solved with an analytic planar IK (rotations about world X), arms / spine / tail / head
get procedural secondary motion. Everything ends up as pose-bone quaternion / location keys.
"""
import math

try:
    import bpy
    from mathutils import Matrix, Vector, Quaternion
except ImportError:  # allows testing the planar maths outside Blender
    bpy = None

TAU = 2.0 * math.pi
FPS = 24
N = 24                         # frames per cycle (frame_end = 1 + N)
V = 0.64                      # stride speed, m/s
DUTY = 0.75                    # fraction of the cycle each hoof is on the ground
T = N / FPS
LSTEP = V * T * DUTY           # length of one stance, metres
DROP = 0.08                 # body crouch relative to the rest pose
PHASE = {'HL': 0.0, 'FL': 0.25, 'HR': 0.5, 'FR': 0.75}   # touch-down phase (lateral sequence)
LEGS = {
    'FL': ['fore_upper.L', 'fore_lower.L', 'fore_cannon.L', 'fore_hoof.L'],
    'FR': ['fore_upper.R', 'fore_lower.R', 'fore_cannon.R', 'fore_hoof.R'],
    'HL': ['hind_thigh.L', 'hind_shin.L', 'hind_cannon.L', 'hind_hoof.L'],
    'HR': ['hind_thigh.R', 'hind_shin.R', 'hind_cannon.R', 'hind_hoof.R'],
}
LIFT = {'F': 0.12, 'H': 0.12}   # hoof lift height in swing
GF = (0.0, 0.6)              # fore cannon tilt: offset, swing fold (rad)
GH = (-0.30, -0.35, 0.6)     # hind cannon tilt: offset, swing flex (rad), lean follow
CLEAR = 0.001                  # contact margin above the ground (toe head over its rest height)


# ----------------------------------------------------------------------------- planar helpers
def ang(v):
    return math.atan2(v[1], v[0])


def rot2(v, a):
    c, s = math.cos(a), math.sin(a)
    return (v[0] * c - v[1] * s, v[0] * s + v[1] * c)


def add(a, b):
    return (a[0] + b[0], a[1] + b[1])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def mul(a, k):
    return (a[0] * k, a[1] * k)


def norm(a):
    return math.hypot(a[0], a[1])


def smooth_bump(s, p=1.5):
    return math.sin(math.pi * s) ** p


def foot_target(u, kind, yc, zc):
    """Foot (toe head) y, z, hoof pitch psi, swing parameter (None in stance) for cycle phase u (0..1) of that leg."""
    if u < DUTY:
        return yc - LSTEP / 2 + LSTEP * (u / DUTY), zc, 0.0, None
    s = (u - DUTY) / (1.0 - DUTY)
    y0, y1 = yc + LSTEP / 2, yc - LSTEP / 2
    m = V * T * (1.0 - DUTY)       # keeps the body-frame velocity continuous with the stance
    h00, h10 = 2 * s ** 3 - 3 * s ** 2 + 1, s ** 3 - 2 * s ** 2 + s
    h01, h11 = -2 * s ** 3 + 3 * s ** 2, s ** 3 - s ** 2
    y = h00 * y0 + h10 * m + h01 * y1 + h11 * m
    z = zc + LIFT[kind] * smooth_bump(s, 1.5)
    psi = 0.50 * math.sin(math.pi * s) ** 2 * (1.0 - 0.8 * s)
    return y, z, psi, s


def solve_leg(J1p, Fp, psi, s, rest, is_fore):
    """Planar IK. J1p/Fp: hip and toe-head (y, z). Returns absolute pitch phi1..phi4 and joint positions J1..J4, F."""
    s1, s2, s3, s4 = rest['s']
    l1, l2, l3 = norm(s1), norm(s2), norm(s3)
    A = sub(Fp, rot2(s4, psi))                       # hoof head (J4)
    Dv = sub(A, J1p)
    D = norm(Dv)
    flex = 0.0 if s is None else math.sin(math.pi * s) ** 2
    lean = math.atan2(A[0] - J1p[0], J1p[1] - A[1])          # >0: hoof behind the hip
    if is_fore:
        gam = 0.35 * lean + GF[0] + GF[1] * flex              # cannon folds back in swing
    else:
        gam = GH[0] + GH[2] * lean + GH[1] * flex             # hock flexes in swing
    J3d = (A[0] - l3 * math.sin(gam), A[1] + l3 * math.cos(gam))   # desired carpus / hock
    d_des = norm(sub(J3d, J1p))
    d_lo = max(abs(D - l3), abs(l1 - l2) + 0.01)
    d_hi = min(D + l3, l1 + l2 - 0.01)
    ok = d_lo <= d_hi
    if ok:
        d0 = d_hi - 0.07                      # soft saturation near full extension (no kink in the carpus path)
        if d_des > d0:
            d_des = d0 + (d_hi - d0) * math.tanh((d_des - d0) / (d_hi - d0))
        d = min(max(d_des, d_lo), d_hi)
    else:
        d = d_hi
    u = mul(Dv, 1.0 / D)
    perp = (-u[1], u[0])
    a = (d * d - l3 * l3 + D * D) / (2 * D)
    h = math.sqrt(max(d * d - a * a, 0.0))
    c1 = add(add(J1p, mul(u, a)), mul(perp, h))
    c2 = add(add(J1p, mul(u, a)), mul(perp, -h))
    J3 = min((c1, c2), key=lambda p: norm(sub(p, J3d)))
    e = sub(J3, J1p)
    de = norm(e)
    ue = mul(e, 1.0 / de)
    pe = (-ue[1], ue[0])
    a2 = (l1 * l1 - l2 * l2 + de * de) / (2 * de)
    h2 = math.sqrt(max(l1 * l1 - a2 * a2, 0.0))
    k1 = add(add(J1p, mul(ue, a2)), mul(pe, h2))
    k2 = add(add(J1p, mul(ue, a2)), mul(pe, -h2))
    # elbow (fore) points back (+y), stifle (hind) points forward (-y)
    J2 = max((k1, k2), key=lambda p: p[0]) if is_fore else min((k1, k2), key=lambda p: p[0])
    phi1 = ang(sub(J2, J1p)) - ang(s1)
    phi2 = ang(sub(J3, J2)) - ang(s2)
    phi3 = ang(sub(A, J3)) - ang(s3)
    return (phi1, phi2, phi3, psi), (J1p, J2, J3, A, Fp), ok


# ----------------------------------------------------------------------------- Blender part
def main():
    rig = bpy.data.objects['rig']
    bones = rig.data.bones
    pbones = rig.pose.bones

    M = {b.name: b.matrix_local.copy() for b in bones}
    Minv = {n: m.inverted() for n, m in M.items()}
    M3 = {n: m.to_3x3() for n, m in M.items()}
    M3i = {n: m.inverted() for n, m in M3.items()}
    parent = {b.name: (b.parent.name if b.parent else None) for b in bones}

    def rotw(name, rx=0.0, ry=0.0, rz=0.0):
        """Quaternion basis equivalent to a world-axis rotation (Rz Ry Rx) about the bone head."""
        R = (Matrix.Rotation(rz, 3, 'Z') @ Matrix.Rotation(ry, 3, 'Y') @ Matrix.Rotation(rx, 3, 'X'))
        return (M3i[name] @ R @ M3[name]).to_quaternion()

    # ---- leg rest geometry (planar y, z) and contact heights
    rest = {}
    for k, chain in LEGS.items():
        heads = [bones[n].head_local for n in chain]
        tail = bones[chain[3]].tail_local
        pts = [h for h in heads] + [tail]
        p2 = [(p.y, p.z) for p in pts]
        segs = [sub(p2[i + 1], p2[i]) for i in range(4)]
        hip = heads[0]
        yc = hip.y + (-0.02 if k[0] == 'F' else -0.01)
        rest[k] = {'s': segs, 'J': pts, 'yc': yc, 'zc': tail.z + CLEAR}

    names_body = ['pelvis', 'spine1', 'spine2', 'spine3']

    def frame_pose(u, dbg=None):
        ph = TAU * u
        out = {}       # name -> (location Vector or None, Quaternion)
        B = {}

        # ----- body: crouch, bob, gentle pitch/roll
        bob = 0.012 * math.cos(2 * ph - 0.6)
        pitch = 0.03 + 0.022 * math.sin(2 * ph + 0.4) + 0.008 * math.sin(ph + 0.8)   # +0.05: shoulders lower (forelegs are short)
        roll = 0.025 * math.sin(ph + 1.3)
        d = Vector((0.0, 0.006 * math.sin(2 * ph + 1.0), -DROP + bob))
        qp = rotw('pelvis', rx=pitch)      # no pelvis roll: it would shift the hips sideways and make planted hooves creep in x
        B['pelvis'] = Matrix.Translation(M3i['pelvis'] @ d) @ qp.to_matrix().to_4x4()
        spine_amp = {'spine1': 0.012, 'spine2': 0.010, 'spine3': 0.008}
        for i, n in enumerate(['spine1', 'spine2', 'spine3']):
            B[n] = rotw(n, rx=spine_amp[n] * math.sin(2 * ph + 0.9 + 0.3 * i)).to_matrix().to_4x4()

        P = {}
        for n in names_body:
            par = parent[n]
            P[n] = (M[n] @ B[n]) if par is None else (P[par] @ Minv[par] @ M[n] @ B[n])
        Dm = {n: P[n] @ Minv[n] for n in names_body}

        # ----- legs
        for k, chain in LEGS.items():
            r = rest[k]
            parn = parent[chain[0]]
            Dpar = Dm[parn]
            J1 = r['J'][0]
            J1p3 = Dpar @ J1
            uleg = (u - PHASE[k]) % 1.0
            y, z, psi, s = foot_target(uleg, k[0], r['yc'], r['zc'])
            phis, js, ok = solve_leg((J1p3.y, J1p3.z), (y, z), psi, s, r, k[0] == 'F')
            if dbg is not None:
                dbg.setdefault('reach', []).append((k, ok))
                dbg.setdefault('foot', {})[k] = (y, z, s is None)
            Dprev = Dpar
            for i in range(4):
                Ji = r['J'][i]
                Jp = Vector((J1p3.x + (Ji.x - J1.x), js[i][0], js[i][1]))
                Di = Matrix.Translation(Jp) @ Matrix.Rotation(phis[i], 4, 'X') @ Matrix.Translation(-Ji)
                Bi = Minv[chain[i]] @ Dprev.inverted() @ Di @ M[chain[i]]
                out[chain[i]] = (None, Bi.to_quaternion())
                if dbg is not None:
                    dbg['trans'] = max(dbg.get('trans', 0.0), Bi.to_translation().length)
                Dprev = Di

        # ----- upper body
        pit_tot = pitch
        out['torso1'] = (None, rotw('torso1', rx=-0.75 * pit_tot, ry=0.6 * roll, rz=0.06 * math.sin(ph + 0.4)))
        out['torso2'] = (None, rotw('torso2', rx=-0.20 * pit_tot, rz=0.04 * math.sin(ph + 0.2)))
        out['torso3'] = (None, rotw('torso3', rx=-0.05 * pit_tot, ry=-0.3 * roll, rz=0.03 * math.sin(ph)))
        out['neck1'] = (None, rotw('neck1', rx=0.012 * math.sin(2 * ph + 1.4), rz=-0.04 * math.sin(ph + 0.4)))
        out['neck2'] = (None, rotw('neck2', rx=-0.015 * math.sin(2 * ph + 1.0), rz=-0.03 * math.sin(ph + 0.3)))
        out['head'] = (None, rotw('head', rx=0.02 * math.sin(2 * ph + 0.5), rz=-0.04 * math.sin(ph + 0.2)))

        # ----- arms: opposite to the same-side foreleg
        for side, pk in (('L', 0.30), ('R', 0.80)):
            c = math.cos(ph - TAU * pk)          # +1: arm back, -1: arm forward
            out['clavicle.' + side] = (None, rotw('clavicle.' + side, rx=-0.03 * c))
            out['arm_upper.' + side] = (None, rotw('arm_upper.' + side, rx=0.30 * c, ry=0.0))
            fwd = 0.5 * (1.0 - math.cos(ph - TAU * pk - 0.5))
            out['arm_lower.' + side] = (None, rotw('arm_lower.' + side, rx=-(0.12 + 0.35 * fwd)))
            out['hand.' + side] = (None, rotw('hand.' + side, rx=-0.10 * fwd + 0.08 * c))

        # ----- tail: travelling wave
        for i, n in enumerate(['tail1', 'tail2', 'tail3', 'tail4']):
            out[n] = (None, rotw(n, rx=0.05 * math.sin(2 * ph - 0.5 * i - 0.8),
                                 rz=(0.16 + 0.04 * i) * math.sin(ph - 0.7 * i - 0.4)))

        for n in names_body:
            if n == 'pelvis':
                out[n] = (B[n].to_translation(), B[n].to_quaternion())
            else:
                out[n] = (None, B[n].to_quaternion())
        return out

    # ---- build the action
    for a in list(bpy.data.actions):
        if a.name == 'walk':
            bpy.data.actions.remove(a)
    act = bpy.data.actions.new('walk')
    if rig.animation_data is None:
        rig.animation_data_create()
    rig.animation_data.action = act

    dbg = {}
    frames = {}
    for f in range(1, N + 1):
        frames[f] = frame_pose((f - 1) / N, dbg if f > 0 else None)
    frames[N + 1] = frames[1]            # exact loop closure

    # quaternion hemisphere continuity
    prev = {}
    for f in range(1, N + 2):
        for n, (loc, q) in frames[f].items():
            if n in prev and prev[n].dot(q) < 0:
                q = Quaternion((-q.w, -q.x, -q.y, -q.z))
                frames[f][n] = (loc, q)
            prev[n] = q
    # make the last frame identical to the first (re-flip safe)
    frames[N + 1] = {n: (loc, Quaternion(frames[1][n][1])) for n, (loc, q) in frames[1].items()}
    for n in frames[N + 1]:
        if frames[N][n][1].dot(frames[N + 1][n][1]) < 0:
            # keep the close at the exact start pose: flip both neighbours instead (rare, shown by dbg)
            dbg.setdefault('flip', []).append(n)

    names = list(frames[1].keys())
    for n in names:
        has_loc = frames[1][n][0] is not None
        comps = []
        if has_loc:
            comps += [('location', i) for i in range(3)]
        comps += [('rotation_quaternion', i) for i in range(4)]
        for prop, idx in comps:
            fc = act.fcurves.new(data_path='pose.bones["%s"].%s' % (n, prop), index=idx, action_group=n)
            fc.keyframe_points.add(N + 1)
            for j, f in enumerate(range(1, N + 2)):
                loc, q = frames[f][n]
                val = loc[idx] if prop == 'location' else q[idx]
                kp = fc.keyframe_points[j]
                kp.co = (float(f), float(val))
                kp.interpolation = 'LINEAR'
            fc.update()

    act.use_frame_range = True
    act.frame_start = 1
    act.frame_end = 1 + N
    act['speed_mps'] = V
    sc = bpy.context.scene
    sc.render.fps = FPS
    sc.frame_start = 1
    sc.frame_end = 1 + N
    for pb in pbones:
        pb.rotation_mode = 'QUATERNION'

    if DEBUG:
        run_debug(rig, dbg)


DEBUG = False


def run_debug(rig, dbg):
    sc = bpy.context.scene
    body = bpy.data.objects['body']
    lines = []
    lines.append('trans max %.6f  reach_fail=%s  flips=%s' % (
        dbg.get('trans', 0), [r for r in dbg.get('reach', []) if not r[1]][:6], dbg.get('flip')))
    vg = {g.index: g.name for g in body.vertex_groups}
    groups = {}
    for v in body.data.vertices:
        for g in v.groups:
            if g.weight > 0.5 and vg[g.group] in ('fore_hoof.L', 'fore_hoof.R', 'hind_hoof.L', 'hind_hoof.R',
                                                  'fore_toe.L', 'fore_toe.R', 'hind_toe.L', 'hind_toe.R'):
                groups.setdefault(vg[g.group], []).append(v.index)
    toe = {'FL': 'fore_toe.L', 'FR': 'fore_toe.R', 'HL': 'hind_toe.L', 'HR': 'hind_toe.R'}
    hist = {k: [] for k in toe}
    minz_all = []
    trk = {}
    for f in range(1, N + 2):
        sc.frame_set(f)
        dg = bpy.context.evaluated_depsgraph_get()
        ob = body.evaluated_get(dg)
        me = ob.to_mesh()
        zs = [v.co.z for v in me.vertices]
        minz_all.append(min(zs))
        gz = {}
        for g, idxs in groups.items():
            gz[g] = min(me.vertices[i].co.z for i in idxs)
        ob.to_mesh_clear()
        for pb in rig.pose.bones:
            for end, p in (('h', pb.head), ('t', pb.tail)):
                trk.setdefault(pb.name + end, []).append(Vector((p.x, p.y - V * (f - 1) / FPS, p.z)))
        for k, b in toe.items():
            pb = rig.pose.bones[b]
            hy = pb.head.y - V * (f - 1) / FPS
            hist[k].append((f, round(hy, 4), round(pb.head.z, 4), round(gz[b], 4), round(pb.head.x, 4)))
    lines.append('mesh min z over frames: min=%.4f max=%.4f' % (min(minz_all), max(minz_all)))
    for k, h in hist.items():
        lines.append(k + ' ' + ' '.join('%d:y%.3f,z%.3f,mz%.3f,x%.3f' % x for x in h))
    stats = []
    for nme, pts in trk.items():
        d1 = [(pts[i + 1] - pts[i]).length for i in range(len(pts) - 1)]
        d2 = [((pts[i + 1] - pts[i]) - (pts[i] - pts[i - 1])).length for i in range(1, len(pts) - 1)]
        stats.append((max(d2), max(d1), nme, d2.index(max(d2)) + 1))
    stats.sort(reverse=True)
    at6 = []
    for nme, pts in trk.items():
        for fi in (5, 6, 7):
            at6.append((((pts[fi + 1] - pts[fi]) - (pts[fi] - pts[fi - 1])).length, nme, fi))
    at6.sort(reverse=True)
    lines.append('TOP d2 at idx 5-7: ' + ' | '.join('%.3f %s %d' % s for s in at6[:10]))
    lines.append('TOP accel (maxd2, maxd1, bone, frame0): ' + ' | '.join('%.3f %.3f %s %d' % s for s in stats[:12]))
    open('debug_out.txt', 'w').write('\n'.join(lines))


if bpy is not None:
    main()
