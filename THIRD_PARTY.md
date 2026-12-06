# Third-party material and licenses

The harness code in this repository is MIT (see `LICENSE`). Everything below keeps its own license.

## Test set (meshes and animation)

| Item | Source | License | How it is used |
|---|---|---|---|
| Humanoid mannequin (`test_set/pub-humano`) | Quaternius, *Universal Animation Library* v2.0 Standard (`UAL1_Standard.glb`), https://quaternius.com/packs/universalanimationlibrary.html | CC0 1.0 | Rescaled to 1.80 m; the rig and the `Walk_Loop` clip are the artist reference |
| Four-armed mannequin (`test_set/pub-4brazos`) | Derived from the same mannequin: each arm (upper arm → fingers) duplicated 30 cm lower, with its bones and weights | CC0 1.0 (derivative of CC0) | Open stand-in for a four-armed monster |
| Horse (`test_set/pub-caballo`) | Quaternius, *Farm Animals Pack* (`Horse.blend`), https://opengameart.org/content/lowpoly-animated-farm-animal-pack (zip sha256 `9ff42b7e2445eaf259e4734c08172637db92e4b59a6145909ac56d946152c39b`) | CC0 1.0 | Rescaled to 1.59 m, subdivided ×2 (347 → 5,762 vertices), IK foot controllers re-parented to the cannon bones; `Walk` cycle frames 1–33 are the artist reference |

A private, held-out test set (a humanoid and a four-armed monster from an unreleased game) is scored with the same harness.
Only aggregate numbers from it are published.

## Contestants and tools

| Tool | Version used | License |
|---|---|---|
| UniRig (VAST-AI-Research) | commit `6793c66`, checkpoint *Articulation-XL2.0* from Hugging Face `VAST-AI/UniRig` | MIT (code and weights) |
| Mesh2Motion app | commit `342da149` (`SkinningAlgorithm`, `HandHelper` used unmodified) | MIT (code) |
| Mesh2Motion assets (human/horse skeletons, `walk` clips) | app.mesh2motion.org assets, Nov 2026 | CC0 1.0 |
| Codex CLI + `gpt-6.1-terra` | Codex CLI 0.163.0, reasoning effort *ultra*, sandbox `workspace-write` | Agent outputs (scripts) are included as artifacts |
| Blender | 4.2.0 (`a51f293548ad`), Windows and Linux builds | GPL-2.0-or-later (used as a tool; the bpy scripts here are MIT, which is GPL-compatible) |
| Jolt Physics / JoltPhysics.js (`jolt-physics` npm) | 1.1.1 (WASM) | MIT |
| Contraste (physics core used by the harness) | vendored in `contraste/` | MIT (same authors as this repository) |
| gltf-transform + meshoptimizer | 4.1.1 / 0.22.0, only to decode the meshopt-compressed Mesh2Motion clips | MIT |

## Animation track (v2)

| Item | Source | License | How it is used |
|---|---|---|---|
| Creature meshes (bug, centaur, gorilla) in `animation/rigs/` | Generated with Microsoft TRELLIS (`JeffreyXiang/TRELLIS-image-large`, repo `microsoft/TRELLIS`) from the project's own concept images, then retopologised to 25,000 triangles | TRELLIS: MIT | Fixed rigs the contestants animate |
| Rigs (`animation/rigs/*.glb`) and animation scripts (`animation/agent_scripts/`) | Written by the AI contestants named in the files | Published as benchmark artifacts under the repository MIT licence | Inputs and outputs of the track |
