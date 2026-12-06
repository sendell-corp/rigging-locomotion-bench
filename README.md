# Rigging & Locomotion Benchmark

**Can an AI rig a creature it has never seen and then make it walk over real terrain without cheating physics?**
This benchmark measures both halves on the same footing: automatic metrics fixed before any contestant was run, a
deterministic physics check in Jolt, and creatures that are not only humans: a humanoid, a horse and a four-armed monster.

- **Track R (rigging):** bare mesh → skeleton + skin weights. Judged on validity, topology, bones inside the body, symmetry,
  weights and how the mesh deforms when every joint bends.
- **Track L (locomotion):** the artist's rig is fixed; the contestant makes it walk 10 m on five routes: flat, a 90° turn,
  a 10° ramp up and down, stairs up and down, and uneven ground. Judged on foot sliding, ground penetration, floating,
  reaching the goal and, in a physics simulator, on how much "invisible hand" the motion needs.

Everything is open: the harness, the thresholds, the open test set (CC0 meshes), every number, and the scripts the LLM
agent wrote. A private held-out set (two characters from an unreleased game) is scored with the same harness; only
its aggregate numbers are published, so it can keep acting as an unseen exam.

## Leaderboard (run of 2026-12-04, thresholds v2)

Fewer flags is better. A *flag* means a metric crossed its pre-registered threshold ([METRICS.md](METRICS.md)).
Rows in *italics* are references and are not ranked.

### Track R · open set (3 meshes)

| # | Contestant | Valid rigs | Right topology | Flags (total) | Deformation p95 (mean) |
|---|---|---|---|---|---|
| 1 | GPT agent (`gpt-6.1-terra` in Codex CLI) writing Blender `bpy` | 3/3 | 3/3 | **4** | 18.5 % |
| 2 | Mesh2Motion (template + hand-placed markers) | 3/3 | 1/3 | 6 | 17.5 % |
| 3 | UniRig (Articulation-XL2.0 checkpoint) | 3/3 | 1/3 | 9 | 74.1 % |
| — | *Artist's own rig* | 3/3 | 2/3 | 2 | 15.5 % |
| — | *Classic baseline: artist skeleton + Blender heat weights* | 3/3 | 2/3 | 4 | 14.7 % |

Per mesh (flags):

| Contestant | Humanoid | Four-armed | Horse |
|---|---|---|---|
| GPT agent | 2 (smoothness, deformation) | **0** | 2 (inside, smoothness) |
| Mesh2Motion | **0** | 2 (topology: the template has two arms) | 4 |
| UniRig | 1 (smoothness) | 4 (topology: two of the four arms are missed) | 4 |

### Track L · open set (3 creatures × 5 routes = 15 runs each)

| # | Contestant | Goals reached | Flags (total) | Foot sliding (mean) | Physics evaluated |
|---|---|---|---|---|---|
| 1 | GPT agent writing a procedural, terrain-aware walk | 15/15 | **24** | 0.3 cm/step | 12/15 |
| 2 | Mesh2Motion «walk» clip (standard retarget + standard adapter) | 15/15 | 45 | 12.0 cm/step | 10/15 |
| — | *Procedural reference (Forja method; knows the metrics)* | 10/10 | 24 | 2.1 cm/step | 8/10 |
| — | *Artist's own walk cycle (standard adapter)* | 10/10 | 28 | 17.7 cm/step | 7/10 |

What the flags say:

- **The GPT agent plants its feet almost perfectly.** It slides 0 cm/step on the humanoid and about 0.1–1 cm/step on the
  others. Every run reaches its goal. It reads the ground height and climbs the stairs.
  - In Jolt its walks need *more* invisible hand than the artist's cycle (0.8–1.1 × body weight against 0.68). They are
    stiff, with little sway of the body over the stance foot.
  - On the horse, the body clips into the ramp, stairs and uneven ground: 12–75 cm. The agent placed the hooves but not
    the 2 m-long body.
- **Mesh2Motion's library walk is fluid but terrain-blind.** It slides 6–19 cm/step after the standard retarget. Its
  lowest physics residual on flat ground is 0.76 × weight on the humanoid. On stairs it sinks 21 cm (humanoid) and
  86 cm (horse).
- **The physics check is skipped when a clip sinks the mesh more than 10 cm under the terrain.** A ragdoll that starts
  inside the ground gives numbers about the ejection, not about the walk, so those runs are marked "not evaluated".

### Private held-out set (aggregates only)

| Track | Contestant | Runs | Flags (total) |
|---|---|---|---|
| R | UniRig | 2 meshes | 4 |
| R | GPT agent | 2 meshes | 5 |
| R | Mesh2Motion | 2 meshes | 5 |
| L | GPT agent | 5 routes | 10 (goals 5/5, sliding 0.0 cm/step) |
| L | Mesh2Motion | 5 routes | 14 (goals 5/5, sliding 6.7 cm/step) |

On the private humanoid (a long, layered coat), UniRig ranks first in rigging. The GPT agent's skin bleeds between
legs and coat. On the private four-armed monster, only the GPT agent finds all four arms.

## Can the metrics be trusted?

Before reading any contestant, defects were injected on purpose into clean rigs and clips, on the open humanoid and on
the private one.

- **Rigging: 14 of 14 detected.** The injected defects: arm weights mixed between both arms, a bone 15 cm outside the
  body, a zero-length bone, a missing arm, un-normalized weights, noisy weights and a double root.
- **Locomotion: 15 of 16 detected.**
  - The kinematic checks hit the seeded values exactly: +3.00 cm/step of sliding, +2.00 cm of penetration, 100 % of
    frames floating.
  - Jolt sees floating, body drag, a 15° trunk lean (through the invisible-hand torque) and a 12° side lean (through the
    zero-moment point).
  - **The miss:** on the open mannequin, a 2 cm penetration did not lower the vertical residual.
  - **Not applicable by design:** a foot that slides on its own is invisible to the rigid ragdoll. The kinematic metric
    catches it.
- **Jolt is deterministic.** Every simulation was run twice and both runs matched bit for bit, 65 out of 65 (sha256 of
  the force trace).

Full table: [`results/defectos.csv`](results/defectos.csv) and the aggregate for the private set in
[`results/defectos_privado_agregado.csv`](results/defectos_privado_agregado.csv).

## Contestants and protocol

| Contestant | What it does | Notes |
|---|---|---|
| **UniRig** | Autoregressive skeleton + skinning network (SIGGRAPH 2025) | Seed 12345, one run per mesh (deterministic). On Windows the `flash_attn` 2.7.4 wheel returned NaN in the skinning model, so flash attention is disabled only in PTv3 (`harness/unirig_config_sinflash.py`). The two are mathematically equivalent. |
| **Mesh2Motion** | Template skeleton the user fits by moving joints, then its own `SkinningAlgorithm` | The *human* template for humanoids and the four-armed monster (it has no four-armed template), the *horse* template for the horse. Single-bone hands. Markers were placed **by hand** on orthographic views ([`mesh2motion_markers/`](mesh2motion_markers)), without looking at the reference rig. One depth-correction pass is documented in the marker file. |
| **GPT agent** | `gpt-6.1-terra` (Codex CLI, reasoning *ultra*, sandboxed) writes a Blender script | Same prompt in Spanish and English ([`agents/prompts/`](agents/prompts)). Tools: headless Blender 4.2.0 and a 4-view render. Limits: 10 tool runs / 30 min for rigging, 12 runs / 40 min for walking. It never sees the metrics. Its scripts are re-executed by the harness in Blender 4.2.0, and the re-executed output is the one scored. One attempt per task in this run. |
| References | Artist's rig and walk cycle, Blender's heat weights, a procedural walker | Shown, never ranked |

Out of this run: SkinTokens (needs ≥ 14 GB of VRAM), commercial services (Tripo, Meshy, Anything World: paid credits or
licences that forbid public results), Mixamo and AccuRig (manual web/desktop tools), and RL controllers (GPU time).
The harness accepts them as adapters.

## Reproduce

See [REPRODUCE.md](REPRODUCE.md). In short: Blender 4.2.0 (one version for everything), Python with numpy (Blender's own
works), Node ≥ 22.6 for the physics (`.ts` runs directly), and the open test set in [`test_set/`](test_set).

## Honest limits

- **There is no single correct skeleton.** CD-J2J against the artist's rig is informative only, so the weight of the
  benchmark is on deformation and locomotion.
- **The topology classifier is height-based.** It is reliable on humanoids, but on the horse it misreads ears and
  muzzle chains: the artist's own horse rig is flagged too. Read horse topology flags with care.
- **The physics numbers rank contestants on the same creature.**
  - They are not absolute: the residual depends on the ragdoll's capsule model and on the motor stiffness (6 Hz, chosen
    on the artist clips before any contestant).
  - The physical flags compare against the creature's own artist walk.
  - The sanity check (the real centre of pressure inside the Jolt contacts) holds in a median of 85 % of the evaluated
    frames.
- **One attempt per non-deterministic contestant.** The design asks for 3 attempts (median and best) for LLM agents;
  that is the next run.
- **No human blind evaluation yet.** Anonymous side-by-side clips are rendered for it.

## Animation track (v2): 3 creatures × walk / run / attack × 4 models

*Resumen en español:* nueva pista de animación. Cuatro modelos (GPT 6.1 Terra, Claude Sonnet 5.5, Opus 5.5 y Fable 5.2)
animan tres criaturas (bicho de 6 patas, centauro y gorila) caminando, corriendo y atacando, con un esqueleto fijo por
criatura. Las banderas automáticas apenas separan a los modelos (1 a 5 en 9 tareas); el juicio visual sí, y a veces
contradice las cifras. Es un intento por tarea, con esqueletos prestados, y el juez visual es una IA de la misma casa que
tres de los concursantes: **no alcanza para decir qué modelo anima mejor.** Faltan repeticiones, jueces humanos a ciegas y
más criaturas. Si quieres calificar los clips, abre un issue con tus notas.

Everything lives in [`animation/`](animation). The design and thresholds
([`animation/DISENO-ANIM.md`](animation/DISENO-ANIM.md), `harness/umbrales.anim.json`) were fixed before any contestant ran
and were checked with 15 seeded defects (15/15 caught) and a synthetic gait test (34/36 patterns classified correctly; the
two misses are canter vs. lateral-sequence walk).

**Setup.** Each model gets one creature rig, writes a Blender `bpy` script that creates the `walk`, `run` or `attack`
action, and may look at its own result through a contact-sheet tool (12 tool runs and 30 min per task). The same fixed rig
is used for all four models: creature 1 uses the Claude Opus 5.5 rig, creatures 3 and 5 use Claude Sonnet 5.5 rigs (the rigs
with the fewest rigging flags in track R). **One attempt per task, 36 tasks.**

**Meshes and licences.** All three creatures were rigged on the open **TRELLIS** meshes (Microsoft TRELLIS, MIT), the ones
from the open v2 creature set. No mesh from a non-open generator is in this repository or in any clip. Rigs are in
[`animation/rigs/`](animation/rigs) (`.glb`: TRELLIS mesh + the armature and skin weights written by the model named in the file).

### Results

Automatic flags (lower is better; a task with no valid action counts as 8) and visual judgment (good / mediocre / broken):

| Contestant | Flags (9 tasks) | Clean tasks | Visual: good / mediocre / broken | Total time | Looks / PNGs opened |
|---|---|---|---|---|---|
| GPT `gpt-6.1-terra` (Codex, ultra) | **1** | 8 | 4 / 5 / 0 | 42 min | 24 / 0 |
| Claude Fable 5.2 | **1** | 8 | 4 / 4 / 1 | 229 min | 26 / 30 |
| Claude Opus 5.5 | **2** | 7 | 6 / 1 / 2 | 256 min | 31 / 45 |
| Claude Sonnet 5.5 | **5** | 4 | 2 / 7 / 0 | 154 min | 53 / 35 |

Full per-task table with every metric and the visual note: [`animation/results/TABLAS-ANIM.md`](animation/results/TABLAS-ANIM.md)
(Spanish), machine-readable in `tablas-anim.json`, per-task metrics in `animation/results/per_task/`, judgments in
[`visual_judgment.json`](animation/results/visual_judgment.json), and the scripts each model wrote in
[`animation/agent_scripts/`](animation/agent_scripts).

What stands out:

- **The flags barely separate the models.** Between 1 and 5 flags in 9 tasks; almost everything passes.
- **The visual judgment does separate them, and sometimes disagrees with the numbers.** Fable's fast centaur gallop has
  0 flags and is judged *broken* (front legs bend into S shapes). Opus's gorilla run has 0 flags and is judged *broken*
  (limbs cross through each other). Opus's gorilla attack also passes and leaves a thread of mesh down to the floor. In the
  other direction, GPT's walks and runs are clean but cautious: slow, with short steps and small blows.
- **GPT never opened an image** (24 calls to the look tool, 0 PNGs viewed) and worked from the printed numbers only.
- **The gorilla is hard for everyone:** its TRELLIS mesh has double walls and looks rubbery in every contestant's clip.

### Cost and time

Notional list-price cost of the 9 tasks per contestant, not an invoice (the runs used flat-rate subscriptions):

| Contestant | Tokens (in / out) | Cost, USD | Source |
|---|---|---|---|
| GPT `gpt-6.1-terra` | 11,031,855 in (10,726,656 cached) / 67,506 out | **≈ 1.18** | Codex logs × official price, read 2026-12-06 on <https://developers.openai.com/api/docs/pricing>: Standard tier, short context, 1.00 / 0.05 (cached) / 5.00 USD per million tokens (in / cached / out). 0.305 + 0.536 + 0.338 = 1.179. With long-context pricing it would be ≈ 2.19. |
| Claude Sonnet 5.5 | see table | 17.45 | `total_cost_usd` reported by the Claude CLI per task, summed (list price × tokens, includes cache discounts) |
| Claude Opus 5.5 | see table | 56.98 | same |
| Claude Fable 5.2 | see table | 81.75 | same, **an estimate**: the CLI used (2.1.312) does not recognise the model name `claude-fable-5-2`, although the API served it |

Per-task tokens, times and cost are in the "Uso por tarea" table of `TABLAS-ANIM.md`. Times include waiting for a lock
because two contestants shared one Blender: Opus and Fable went over the announced 30 minutes on several tasks (the hard
cut at 40 minutes was never reached).

### What this does not show

- **It is not enough to say which model animates best.**
- **One attempt per task.** The same model could land elsewhere on a second run.
- **Borrowed rigs.** Creature 1 uses an Opus rig and creatures 3 and 5 use Sonnet rigs. All four models animate the same
  rig, but the choice is not neutral and may favour some solutions.
- **The visual judge is an AI from the same vendor as three of the contestants** (Claude judges clips made by Claude Sonnet,
  Opus and Fable, and by GPT). The judgment was made by looking at clips and contact sheets, unblinded.
- **Flags detect defects, not quality.** A clip with no flags can still look wrong, and the thresholds (for example the
  one-frame jerk limit) are one reasonable choice among several.
- **Physics (Jolt) was not run** in this track: there is no artist clip to calibrate the "invisible hand" threshold against.
- Tool differences remain: GPT runs at *ultra* effort and Claude at *xhigh*; GPT may run any command in its sandbox while
  Claude has a closed list.

### What would be needed

Several attempts per task (median and best), blind human judges rating anonymised clips on a fixed scale, more creatures
and meshes (including a gorilla without double walls), and a physics stage calibrated per creature.

### Help rate the clips

The nine 2×2 comparison clips (the four models side by side, labelled; compressed to 1280×720) are in
[`animation/grids/`](animation/grids). **How would you rate each model's result?** Open an
[issue](https://github.com/sendell-corp/rigging-locomotion-bench/issues) with your ratings (creature, action, model, good / mediocre / broken, and why). Human ratings are
exactly what this track is missing.

The 4:28 explainer video (Spanish) is linked from the repository release page once published; it is not stored here.

## Layout

```
harness/            metrics, physics, renders, adapters (MIT)
contraste/          minimal data-driven Jolt core used by the physics stage
test_set/           open CC0 meshes, artist rigs and clips, terrain definitions
agents/             prompts, tools and the GPT agent's delivered scripts (open set)
mesh2motion_markers/ hand-placed markers and the views they were placed on
results/            CSV of every metric, seeded-defect validation, calibrations
media/              small clips
animation/          animation track v2: design, harness, results, rigs, agent scripts, 2x2 clips
```

## License

The code is MIT ([LICENSE](LICENSE)). The test set is CC0, and every third-party item is listed in
[THIRD_PARTY.md](THIRD_PARTY.md).
