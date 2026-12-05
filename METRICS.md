# Metrics (thresholds v2)

All thresholds live in `harness/umbrales.v2.json`. Per-mesh calibrations (`harness/calibracion_rig.json`,
`results/calibracion_loco.json`) were fixed **with the artist reference only, before any contestant was measured**.
Every table shows the raw numbers next to the flags. A flag means "worse than the threshold"; fewer flags is better.

## Track R: rigging (mesh without bones → skeleton + skin weights)

Measured inside Blender 4.2.0 (`harness/metricas_rig.py`). The contestant's mesh is matched to the input mesh by a
similarity transform (height, centre, floor).

| Metric | How | Flag if |
|---|---|---|
| Hierarchy | One tree, one root, unique names, no zero-length bones carrying weight | Any failure (the rig is "invalid") |
| Topology | Weighted leaf chains grouped into limbs (tips closer than 0.2·H share a limb) and classed as legs (tip below 0.2·H), head (above 0.75·H and central) or other limbs (arms; a tail on the horse) | Counts differ from the mesh card (`ficha.json`) |
| Bones inside | 9 samples per weighted bone segment; 6-ray parity test; a point within 1.5 % of the height of the surface counts as inside | Worst bone < 90 % inside |
| Symmetry | Mirror error of weighted joints across the mid-plane, % of height | > 2 % |
| Weight coverage | Vertices whose weights sum to 1 ± 1e-3 with ≤ 4 influences | < 100 % |
| Bleeding | Weight mass on bones more than 0.1·H farther away than the nearest bone | > reference + 2 percentage points |
| Smoothness | Dirichlet energy of the weights per mesh edge | > 2 × reference |
| Deformation | Every weighted bone flexed ±60° and twisted ±45°: median over poses of the p95 edge strain, of the volume change and of new self-intersections (between triangles that were > 5 cm apart at rest) | Edge p95 > max(25 %, 1.1 × reference), volume > 10 %, or intersections > max(10, 2 × reference) |
| CD-J2J | Chamfer distance between weighted joints and the reference joints | Informative only (there is no single correct skeleton) |

Ranking within a mesh: fewer flags; tie → lower deformation edge p95.

## Track L: locomotion (the artist's rig is fixed; the contestant makes it walk)

Routes (`harness/terreno.py`, one definition shared by metrics, physics, renders and the agents' tools): flat straight
10 m, flat with a 90° turn (1 m radius), a 10° ramp up and down, 6 + 6 stairs (30 cm tread, 15 cm riser) with a landing,
and uneven ground (±8 cm, ~0.5 m wavelength, seed 11). In-place clips (no root motion) go through the **standard
adapter**, identical for everyone: speed from the planted foot, the cycle repeated along the path, the root raised to the
ground height averaged over 0.6 m. Clips that bring their own root motion are used as is.

### Kinematic (`harness/loco.py`, numpy)

| Metric | How | Flag if |
|---|---|---|
| Foot sliding | Each foot is the rigid solid of its foot bone; contact = some foot point < 2 cm above the terrain in two consecutive frames and low vertical speed; horizontal displacement of the points in contact, per step | > 2 cm/step |
| Penetration | Deepest skinned (LBS) vertex below the terrain | > 1 cm |
| Floating | Frames where the lowest foot vertex is > 2 cm above the terrain | > 5 % |
| Joint limits | Knee/elbow flexion > 150° or hyperextension > 5° (humanoids only) | Any frame |
| Goal | Root within 0.5 m of the goal in ≤ 20 s, never > 1 m from the path | Not reached |

### Physical (`harness/fisica.ts`, Jolt via Contraste, deterministic: every run is executed twice and hashed)

A ragdoll is built from the rig: one capsule per weighted bone (≥ 20 dominant vertices and ≥ 0.4 % of the volume; feet
always kept). **Nude mass model:** the capsule radius used for mass is the 10th percentile of the vertex distances to the
bone axis (loose clothing does not count), masses are proportional to those volumes and scaled to the creature's mass;
the collision radius is the median (feet reach the sole). Joint motors (Jolt SwingTwist) track the clip with an explicit
stiffness `k = I_subtree·(2π·6 Hz)²` and critical damping; the only external help is an "invisible hand" PD on the root.

| Metric | How | Flag if |
|---|---|---|
| Residual force | Mean invisible-hand force / body weight. Lower = more physically plausible | > the creature's own artist clip on flat ground |
| Balance | Zero-moment point demanded by the simulated motion of all bodies (multi-body, point masses) vs the support polygon of the ground contacts reported by Jolt's `ContactListener`, dilated by the foot-capsule radius; % of evaluated frames outside by > 2 cm | > the creature's own artist clip on flat ground |
| Hand torque | Mean invisible-hand torque / (m·g·height). Reported; used to validate the "lean" defect | — |
| Sanity | The *real* centre of pressure (demanded minus the hand) must fall inside the contacts | Reported (`cop_real_dentro_pct`) |

If a clip pushes the skin more than 10 cm under the terrain, physics is **not evaluated** (the ragdoll would start inside
the ground and Jolt would eject it): the table says so instead of printing a meaningless number.

## Validation with seeded defects

Before reading any contestant, each metric must catch a defect injected on purpose into a clean clip/rig, on the public
humanoid and on the private humanoid. Results are in `results/defectos.csv` and in the README.
