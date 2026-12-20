# Alpamayo horizon pipeline

Several self-driving vehicles share one inference server that runs NVIDIA's Alpamayo 1.5 driving
model. One inference takes 0.72–2 s, so a vehicle receives a new plan far less often than it acts,
and the server has to decide which vehicle to serve next. This repository computes the number that
decision needs: the **clearance horizon H**, how long a vehicle's current plan stays safe to follow.

The vehicle computes H when a plan arrives and sends it with its next request, and the server
treats `t + H` as that request's deadline. H is the first time at which the region the ego vehicle
may occupy while tracking its plan can touch the region any other road user may occupy, given only
what is known when the plan arrives. Between inference runs, an on-board safety layer monitors the
scene and applies any emergency manoeuvre needed.

The full derivation, the design choices and the results are in the detailed report,
[`docs/report/system_report.pdf`](docs/report/system_report.pdf) (LaTeX source in
[`docs/report/`](docs/report/)).

**Main result (five development clips, 1,005 plans):** with the adopted design, the median H is
0.60 s, and the predicted regions contain the whole labelled future body of other vehicles in
99.9% of complete two-second windows.

---

## Setup

Requirements: Python ≥ 3.11 and [uv](https://docs.astral.sh/uv/).

```sh
uv sync
```

This creates `.venv` with every dependency and installs the command-line tools listed below.

The data come from the Hugging Face dataset
[`nvidia/PhysicalAI-Autonomous-Vehicles`](https://huggingface.co/datasets/nvidia/PhysicalAI-Autonomous-Vehicles),
pinned to revision `39414de6f0ab867238ad6a0299fcd18b26081b42`. Request access to it, then put a token
in a `.env` file at the repository root:

```
HF_TOKEN=hf_...
```

(`HUGGING_FACE_KEY=` also works.) The token is read and never printed. Without one, the tools fall
back to `hf auth login`.

---

## Running it

### 1. Download and build the development clips

The five development clips are listed in [`clips_development.txt`](clips_development.txt).

```sh
# What would be downloaded, with sizes (downloads nothing), then download it (mostly lidar).
uv run horizon-fetch --clips-file clips_development.txt --features scene --dry-run
uv run horizon-fetch --clips-file clips_development.txt --features scene

# Build each clip's scene (~20 s per clip), then the plans: at every tick, the path the car actually drove next.
uv run horizon-scene build --clips-file clips_development.txt --ego-source offline
uv run horizon-reference recorded --clips-file clips_development.txt --ego-source offline
```

These write `data/raw/`, `data/scene/<clip>/offline/` and `data/reference/<clip>/offline/recorded/`.

To look at a scene in 3D next to the camera videos, with every box projected onto the images:

```sh
uv run horizon-fetch --clips b789fab8-41f1-4cf3-b7f8-a8e94939f67d \
    --features camera_front_wide_120fov:video camera_cross_left_120fov:video camera_cross_right_120fov:video
uv run horizon-scene view --clip b789fab8-41f1-4cf3-b7f8-a8e94939f67d
```

### 2. Compute the horizons and reproduce the report's results

Each command writes into the directory given by `--out`. All but the tube script refuse to overwrite an existing run.

```sh
# H of the final design (tracking tube + state-aware object model + directional test) on all 1,005 plans.
uv run python -m scripts.compare_directional_horizons --out results/directional

# Object-region coverage of the adopted model: predicted regions against the labelled futures.
uv run python -m horizon_pipeline.validation.run_coverage \
    --protocol configs/object_coverage_candidate_v1.json --out results/coverage

# What limits H: change one subsystem at a time and recompute H and coverage.
uv run python -m scripts.sweep_horizon_subsystems --out results/subsystem-sweep

# The ego tracking tube: derivation checks against the nonlinear bicycle, controller comparison.
uv run python -m scripts.t028_ego_tube --out results/ego-tube
```

`configs/object_coverage_candidate_v1.json` also lists 20 reserved clips for an independent
evaluation. They have not been used; keep them unseen until the model is final
(`run_coverage --split reserved_evaluation`).

### 3. The packaged end-to-end runner

One command runs scene → plans → horizons for a list of clips into a fresh directory:

```sh
uv run horizon-pipeline --clips-file clips_development.txt --out results/e2e
```

It writes `manifest.json` (configuration, code and input hashes, status of each clip),
`summary.csv`, and `scene/`, `reference/` and `horizon/` folders. Options:

- `--scenes data/scene` reuses scenes that are already built.
- `--alpamayo-from <dir>` plans with saved Alpamayo trajectories instead of the recorded path. The
  input format is described in [`horizon_pipeline/reference/alpamayo.py`](horizon_pipeline/reference/alpamayo.py).

> **Note:** this runner still uses the first, disk-based solver (`method: baseline` in
> [`configs/horizon.yaml`](configs/horizon.yaml)), kept as a tested reference. The final design runs
> through the scripts in step 2. Registering it as a runner method is listed as future work in the report.

### 4. Tests

```sh
uv run python -m pytest -q
```

There are 245 tests. Use `python -m pytest` rather than plain `pytest`, so that the `scripts`
package can be imported. The tests that need real data run only once `data/raw/` is filled.

---

## How the pipeline is built

```
 Hugging Face dataset (pinned revision)
        │  horizon-catalog   which clips exist and what they contain (index files only)
        │  horizon-fetch     download the selected features, with checksums
        ▼
 data/raw/<clip>/                      raw files, unmodified
        │  horizon-scene build
        ▼
 data/scene/<clip>/<ego_source>/       one world frame, every 0.1 s: ego pose, labelled objects,
        │                              causal velocities, lidar visibility
        │  horizon-reference recorded | alpamayo
        ▼
 data/reference/<clip>/<ego_source>/<source>/   the plans: one rear-axle path per tick (and sample)
        │
        │  H, one per plan, from the scene at the plan's tick only:
        │    ego tracking tube  ⊕  predicted object regions  →  first possible contact
        ▼
 results/<run>/                        horizons.parquet, summary, configuration, hashes
        │
        └─ validation: predicted object regions checked against the labelled futures
```

### Stages and modules (`horizon_pipeline/`)

| Stage | Module | Command | What it does |
|---|---|---|---|
| Raw data | `raw/` | `horizon-catalog`, `horizon-fetch` | Browse the dataset's index; download features filtered to each clip, at a pinned revision, recorded in `data/raw/manifest.json`. |
| Scene | `scene/` | `horizon-scene build`, `horizon-scene view` | Put ego and labelled objects in one world frame on a 10 Hz grid; compute velocities from the past only (backward differences); mark which objects the lidar sees; Rerun viewer with camera videos. |
| Plans | `reference/` | `horizon-reference` | `recorded`: the path the car actually drove next (stand-in plan). `alpamayo`: import saved model trajectories. |
| Ego tube | `horizon/tube.py` | — | Closed-loop tracking error of a kinematic bicycle under pure pursuit, with steering delay and lag, localisation and actuation errors, as a zonotope bound per plan step. |
| Object regions | `horizon/occupancy.py` | — | Predicted region of each road user over time: heading-line, turning and state-aware turning models for vehicles, disks for pedestrians, static objects; follower exclusion. |
| Contact test | `directional.py` | — | Exact separation between the ego's rotating rectangle (heading uncertain within the tube) and a predicted region. |
| Horizon runner | `horizon/run.py`, `solver.py`, `cli.py` | `horizon-run` | One H per plan with provenance (baseline solver). |
| End to end | `pipeline.py` | `horizon-pipeline` | Scene → plans → horizons in a fresh, hashed run directory. |
| Evaluation | `validation/` | `python -m horizon_pipeline.validation.run_coverage` | Whole-body coverage of predicted regions against labelled futures; case inspection and audits. |

Design rules that hold everywhere:

- **Causal.** The horizon for the plan at tick `t` sees only the data of tick `t`. Only the
  evaluation, which plays the role of the environment, reads the future.
- **No tuning on our clips.** Every number in the equations comes from physics, regulation or the
  literature; the clips are used to find which assumption fails and why, not to fit values.
- **Traceable.** Every run records its configuration, input and source hashes, and is marked
  complete only when it finishes.

### Other folders

| Path | Contents |
|---|---|
| `configs/` | Runner configuration and the frozen coverage protocols. |
| `scripts/` | The experiments behind the report's results (see step 2). |
| `tests/` | Unit and real-data tests. |
| `verification/` | Lean 4 proofs of parts of the report's mathematics. |
| `docs/report/` | The detailed report (source and PDF). |
| `docs/GUIDE.md` | Detailed reference for every command, the scene format and the viewer. |
| `tickets/` | The history of decisions and experiments, with their evidence. |
| `old/` | The previous pipeline, kept for reference only. |
