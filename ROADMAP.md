# ROADMAP

16-week development plan, **Mon Dec 7, 2026 → Sat Mar 27, 2027**, mirrored from the Google Calendar schedule (times are America/Denver).

**Agents:** scope work to the **current week's section only**. A week's job is to produce its **Deliverables**; tasks are just the route there. Phase 1 deliverables land in this repo (`ekf-fusion-engine`); later phases build on its `ekf_core` poses. All work follows the invariants in [AGENTS.md](AGENTS.md). No-AI Warmup items are the owner's solo practice. Never implement them, even if a warmup stub (e.g. `ransac_icp.cpp`) is visible in the tree.

---

## How to Read This Plan

Each week has four parts:

| Part | Meaning |
|---|---|
| **Warmup** | Owner's no-AI practice. Not a deliverable, never done by an agent |
| **Tasks** | Work for the AI Build and Weekend Sprint blocks |
| **Deliverables** | Numbered outputs (`W1-D1`, …) with the exact file, tag, or artifact and where it lives |
| **Done when** | The measurable check that decides whether the week's deliverables are accepted |

**A deliverable counts as delivered only when all of these are true:**
1. It's merged to `main` of the named repo (or, for non-code items, saved at the named location).
2. CI is green on that commit.
3. Any number it claims (latency, error, accuracy) is reproducible with a command written in the README.
4. Its checkbox below is ticked, and the commit message references its ID (e.g. `W1-D2: add EuRoC replay`).

If a week's **Done when** check fails, the unfinished deliverables move into the phase buffer (see each phase header), never silently into the next week.

---

## Deliverables at a Glance

| Phase | Repo (default name) | Release tag | Exit deliverable (portfolio-facing) | Acceptance headline |
|---|---|---|---|---|
| 1 | `ekf-fusion-engine` | `v0.2.0` | ESKF library + replay CLI, README benchmark table, Foxglove screenshot | p99 < 50,000 ns; CI enforces sanitizers, format, tidy |
| 2 | `lidar-camera-calib` | `v0.1.0` | Deskew before/after GIF, extrinsic convergence plot, GT label exporter | Median extrinsic error < 1 cm / < 0.5° over ≥ 20 trials |
| 3 | `trt-perception` | `v0.1.0` | C++20 TensorRT wrapper, FP32/FP16/INT8 accuracy & latency table | p99 frame < 15 ms on L4; zero steady-state `cudaMalloc` |
| 4 | `sim2real-eval` | `v0.1.0` | Isaac Lab data generator, ATE/RPE report, 3DGS fly-through video | One script reproduces ATE/RPE + recall; PSNR/SSIM on held-out views |
| 5 | `vision-training` | `v0.1.0` | Training harness, ViT attention figures, training→TensorRT benchmark | PyTorch → TRT FP16 accuracy drop quantified; p99 reported |
| Launch | — | — | Resume, 15-min deck, applications | 10–15 applications sent |

Repo names confirmed Dec 22 (W2-D6; see Open Decisions).

---

## System Architecture (Final Product)

How the five repos fit together once all phases ship. Solid arrows = data flow; dotted arrows = library/API dependency (e.g. `ekf_core` consumed via `FetchContent`). Node labels reference the deliverable IDs that produce them.

```mermaid
flowchart TB
    subgraph DATA["Datasets and Inputs"]
        EUROC[("EuRoC MAV<br/>200 Hz IMU + GT poses")]
        KITTI[("KITTI raw<br/>LiDAR + camera + OXTS IMU")]
        NUSC[("nuScenes mini<br/>3D boxes")]
        COCO[("COCO / KITTI object<br/>+ INT8 calibration set")]
    end

    subgraph P1["Phase 1 · ekf-fusion-engine · v0.2.0"]
        CLI["ekf_cli<br/>EuRoC CSV replay<br/>W1-D3"]
        CORE["ekf_core ESKF<br/>Predict / UpdateVision<br/>Status returns, zero-alloc<br/>W1-D1"]
        INTERP["SE(3) pose interpolation API<br/>W2-D2"]
        MCAP1["MCAP export<br/>W2-D4"]
    end

    subgraph P2["Phase 2 · lidar-camera-calib"]
        DESKEW["LiDAR motion deskew<br/>W3-D2"]
        RANSAC["RANSAC filter +<br/>temporal offset<br/>W4-D2"]
        EXTR["Extrinsic optimizer<br/>Sophus / GTSAM on SE(3)<br/>W4-D1"]
        GTX["GT label exporter<br/>3D boxes to 2D JSON + overlays<br/>W5-D1"]
    end

    subgraph P3["Phase 3 · trt-perception · C++20 · L4 GPU"]
        ONNX["ONNX export"]
        ENG["Engine builder<br/>FP32 / FP16 / INT8<br/>W6-D3"]
        TRT["Zero-copy TensorRT wrapper<br/>CUDA streams, pinned memory<br/>W7-D1"]
        VOX["Live 3D voxel map<br/>back-projected depth / detections<br/>W8-D2"]
    end

    subgraph P4["Phase 4 · sim2real-eval"]
        SIM["Isaac Lab headless sim<br/>stereo + IMU, domain randomization<br/>W9-D1"]
        GEN["Sequence generator<br/>EuRoC-format + exact GT<br/>W9-D2"]
        LOOP["Closed-loop runner<br/>EKF + TRT perception<br/>W10-D1"]
        EVAL["evaluate.sh<br/>ATE/RPE + recall report<br/>W10-D2"]
        SPLAT["3D Gaussian Splatting<br/>PSNR/SSIM + fly-through<br/>W11"]
    end

    subgraph P5["Phase 5 · vision-training"]
        HARN["Training harness<br/>AMP, seeding, spot-safe checkpoints<br/>W12-D1"]
        MODELS["Trained models<br/>backbone · ViT · 3D detector or VLM<br/>W12-W14"]
        AUTOL["Auto-labeling pipeline<br/>W14-D2"]
        EXPORT["Export pipeline<br/>checkpoint to ONNX to TRT engine<br/>W15-D1"]
    end

    subgraph OUT["Portfolio Outputs"]
        FOX["Foxglove Studio"]
        README["READMEs<br/>Benchmarks and Results tables<br/>docs/media figures"]
        LAUNCH["W16 launch<br/>resume · 15-min deck · applications"]
    end

    %% Phase 1
    EUROC --> CLI
    CLI --> CORE
    CORE --> INTERP
    CLI --> MCAP1 --> FOX

    %% Phase 2
    KITTI --> DESKEW
    INTERP -. "ekf_core v0.2.0 poses" .-> DESKEW
    DESKEW --> RANSAC --> EXTR
    EXTR -- "T_camera_lidar" --> GTX
    NUSC --> GTX

    %% Phase 3
    COCO --> ONNX --> ENG --> TRT
    TRT --> VOX
    INTERP -. "poses" .-> VOX

    %% Phase 4
    SIM --> GEN
    GEN -- "EuRoC-format sequences" --> CLI
    GEN --> LOOP
    CORE -. "ekf_core" .-> LOOP
    TRT -. "inference wrapper" .-> LOOP
    LOOP --> EVAL
    SIM --> SPLAT

    %% Phase 5
    KITTI --> HARN
    NUSC --> HARN
    HARN --> MODELS
    MODELS --> AUTOL
    GTX -- "reference labels" --> AUTOL
    MODELS --> EXPORT
    EXPORT -- "new engines" --> TRT

    %% Outputs
    CORE -- "p50/p99 latency" --> README
    EXTR -- "convergence plot" --> README
    TRT -- "precision vs latency table" --> README
    EVAL --> README
    SPLAT --> README
    EXPORT -- "PyTorch vs TRT table" --> README
    README --> LAUNCH
```

---

## Weekly Cadence

| Block | When | Rules |
|---|---|---|
| **No-AI Warmup** (30 min) | Mon/Wed/Fri 7:00–7:30 PM · Tue/Thu 6:00–6:30 PM | Bare terminal/editor, autocomplete OFF, zero AI |
| **AI Build** (90 min) | Tue/Thu 6:30–8:00 PM | One-agent interactive session |
| **Weekend Sprint** (4 hr) | Sat 4:00–8:00 PM (or Sun 6:00–10:00 PM) | Multi-agent (2 by default, max 3 on Pro); separate `git worktree` for tests/CI |

**Session hygiene (applies to every AI block):**
- Start each block with a fresh session and name the deliverable IDs it targets (e.g. "W1 AI Build: W1-D1, W1-D2").
- End each block by ticking delivered items, committing, and filling the Token Log row.

## Phase Overview

| Phase | Weeks | Dates | Theme | Compute |
|---|---|---|---|---|
| 1 | W1–W2 | Dec 7 – Dec 19 | EKF DevOps & C++17 Hardening | Mac (local Docker) |
| 2 | W3–W5 | Dec 21 – Jan 9 | Multi-Sensor Calibration & Ground Truth | Mac |
| 3 | W6–W8 | Jan 11 – Jan 30 | C++20 TensorRT GPU Perception | AWS `g6.xlarge` |
| 4 | W9–W11 | Feb 1 – Feb 20 | Isaac Lab Sim-to-Real & 3DGS | AWS `g6.2xlarge` |
| 5 | W12–W15 | Feb 22 – Mar 20 | Deep Learning, ViTs, 3D Perception & Training→TensorRT | AWS `g6.xlarge` (+ spot) |
| Launch | W16 | Mar 22 – Mar 27 | Resume, Portfolio & Mock Loops | Mac |

**Portfolio rule:** each phase's exit deliverable (README section + GIF/plot) is produced in that phase's final Weekend Sprint, not saved for W16. W16 only polishes.

---

## Environments & Compute

### Local: Apple M4 Pro (arm64, 24 GB)
- Phases 1–2 and W16. Docker images build as `linux/arm64`; CI (GitHub `ubuntu-22.04`) is `x86_64`. Both must stay green.
- **Benchmark reference:** the official p50/p99 numbers for `ekf_core` are measured in the Release build inside the `dev` container on this Mac, and the README states the host. CI numbers are informational only (shared runners are noisy).

### Cloud GPU (Phases 3–5)
All GPU work runs on rented NVIDIA GPUs. Constraints that drove the provider choice:

1. **A full VM, not a container pod.** The workflow depends on Docker + DevContainers + NVIDIA Container Toolkit. Pod-style services (RunPod pods, Vast containers) run *you inside* a container and generally can't run Docker. Connect with VS Code **Remote-SSH**, then "Reopen in Container".
2. **Isaac Lab / Isaac Sim needs an RTX-class GPU** (ray-tracing cores): L4, L40S, A10G, RTX A6000/4090/5090. **A100/H100 won't run Isaac Sim.**
3. **TensorRT engines are GPU-specific.** An engine serialized on an L4 won't load on an A10G. One GPU type is used for all Phase 3/5 benchmarks; rebuild engines from ONNX on any other GPU.
4. **Storage persists, instances don't.** Datasets, checkpoints and engines live on a persistent volume. Stop the instance at the end of every block. A forgotten instance is the single biggest cost risk.

**✅ Decision (Dec 7): AWS EC2 G6, us-east-1.** *Update Dec 21: the AWS projects console pinned the project to **us-east-2 (Ohio)**; quotas were requested there. G6 instances and L4 GPUs are the same in both regions.*

| Use | Instance | GPU | vCPU / RAM | Pricing mode |
|---|---|---|---|---|
| Phase 3 & 5 interactive blocks (**reference GPU** for all TensorRT benchmarks) | `g6.xlarge` | 1× L4 24 GB | 4 / 16 GB | On-demand (~$0.80/h) |
| Phase 4 Isaac Sim / Isaac Lab | `g6.2xlarge` | 1× L4 24 GB | 8 / 32 GB | On-demand (~$0.98/h). 16 GB RAM is too tight for Isaac Sim |
| Phase 5 unattended overnight training | `g6.xlarge` | 1× L4 | 4 / 16 GB | **Spot** (~$0.30–0.40/h). Must checkpoint; spot can be reclaimed with 2 min notice |
| Escalation only if a W13–W14 run won't fit in 24 GB | `g6e.xlarge` | 1× L40S 48 GB | 4 / 32 GB | Spot preferred (~$1.86/h on-demand) |

Both g6 sizes are the same L4 GPU, so TensorRT engines and benchmark numbers stay comparable across Phase 3, 4 and 5.

**GPU budget** *(Dec 2026 estimates from memory; confirm on the AWS pricing page at W5 cloud prep)*:

| Item | Est. hours / size | Est. cost |
|---|---|---|
| Phase 3 (W6–W8), g6.xlarge on-demand | ~25 h | ~$20 |
| Phase 4 (W9–W11), g6.2xlarge on-demand | ~35 h | ~$34 |
| Phase 5 (W12–W15), mix of on-demand + spot | ~50–80 h | ~$30–65 |
| EBS gp3 volume, mid-Jan → late Mar | 200 GB × ~2.5 months | ~$40 |
| Data transfer out (results/videos only) | < 100 GB/month | ~$0 |
| **Total** | | **~$125–160** (budget cap: **$200**) |

**AWS guardrails:**
- **AWS Budgets** alerts at $50, $100, $150 and $200 (actual) plus a forecast alert at $200.
- **Auto-shutdown** on every instance: idle-stop script or `sudo shutdown -h +240` at boot for interactive blocks. Stop, don't just disconnect, at the end of every block.
- **Single persistent EBS volume** (gp3, 200 GB) for `/data`, checkpoints, engines and the Isaac Sim container cache. Stopped instances cost $0 compute, but the volume bills ~$16/month.
- **No Elastic IP** (billed when idle). Connect via the instance's public DNS or SSM Session Manager; update `~/.ssh/config` per launch.
- **Never download datasets back to the Mac.** Pull only results, plots and videos.
- **Root account** has MFA; daily work uses an IAM user/role, not root.

**Optional:** a Jetson Orin Nano / Orin NX turns W15's "training→edge" benchmark into a real edge device result. Decide by W12.

---

## Token & Cost Tracking

**Plan: Claude Pro.** Usage is capped by a rolling 5-hour window plus a weekly limit, not billed per token. Primary gauge is `/usage`.

| Tool | Use |
|---|---|
| `/usage` | **Primary.** % of 5-hour and weekly Pro limits used. Check at the start and end of each block |
| `/context` | Context-window fill. Start a new session before it's near full |
| Status line | Always visible: `model \| dir \| ctx % \| 5h % \| 7d % \| session min` (`~/.claude/statusline.sh`) |
| `npx ccusage` | Daily/weekly token totals from local Claude Code logs; fill the log below from it |
| `/cost` | API-equivalent estimate only. Not billed on Pro, so useful only for comparing sessions |

**Pro-specific risk:** a 3-agent Weekend Sprint can hit the 5-hour cap before the 4-hour block ends. Mitigations: run sprints with 2 agents by default; do planning in one cheap session first, then spawn agents with narrow scopes; if a sprint hits the cap, the remaining time becomes no-AI review/testing time.

**Budget heuristics:**
- AI Build (1 agent, 90 min) is the baseline unit. A Weekend Sprint with 3 agents typically costs **3–5×** a weekday block, because each agent re-reads the repo.
- Cheapest wins: keep `AGENTS.md` and this file tight, start fresh sessions per task rather than one marathon, and give sub-agents narrow file scopes.
- If a week exceeds ~1.5× its usual usage, note why in the log.

### Token Log

| Week | Date | Block | Time | Deliverables targeted | 5h % used (end) | 7d % used (end) | Cloud GPU h / $ | Notes |
|---|---|---|---|---|---|---|---|---|
| W1 | Dec 7 | Planning (unscheduled) | ~2 h | — | | | – | ROADMAP written (deliverables, AWS G6 plan, token tracking); status line set up; Google Calendar cleaned (96 duplicate 12-week events deleted, 48 build/sprint descriptions updated) |
| W1 | Dec 8 | AI Build | | W1-D1, W1-D2 | | | – | |
| W1 | Dec 10 | AI Build | | W1-D1, W1-D2 | | | – | |
| W1 | Dec 12 | Sprint | | W1-D3 – W1-D5 | | | – | |
| W3 | Dec 21 | Catch-up (unscheduled) | | W1-D1 – W1-D5 | | | – | ESKF predict/update + guards written; CI green (5 jobs). AWS: projects console (Builder ID + GitHub, MFA on both), $200 custom budget (25/50/75/100% actual + 100% forecast), Free plan ($100 credit; upgrade to Paid + $200 spend limit before G6). G/VT quota cases (us-east-2, 8 vCPU each, opened Dec 21): on-demand **179788969600986**, spot **179788955800416** |
| W3 | Dec 27 | Sprint (moved from Sat Dec 26) | ~6 h | W3-D1 – W3-D3 | 10% | 3% | – | `lidar-camera-calib` scaffolded (CMake FetchContent of `ekf_core` v0.2.0 tarball + SHA-256 pin, Dev Container, CI green). Deskew (`ComputePointTimes`, `DeskewScan`) + `FitPlane`, 24 tests. KITTI loader + `deskew_eval`. Devkit check: raw scans not motion-compensated; data favours clockwise-from-behind timing despite readme's "counter-clockwise". Metric changed from one hand-picked patch to stacked-scan 0.5 m cube residual. TECHNICALDOCUMENT.md added to the new repo |
| W4 | Dec 28 | Planning + plumbing (unscheduled) | | W4-D1 (setup) | | | – | Design agreed: edge alignment + distance transform, plain Eigen LM on SE(3) (Sophus/GTSAM dropped), OpenCV in `apps/` only. `extrinsic_calib` CLI, `edges.*`, `LoadRectifiedCamera`, OpenCV in Dockerfile/CI/CMake. Then picked up Tue's AI Build early: `calib_core/extrinsic.hpp` (4 functions), stub `src/extrinsic.cpp`, 19 tests, app wired to `OptimizeExtrinsic`. Ring ids from point order verified (64 wraps/scan). Python prototype: cost minimum at published for rotation and lateral t; vertical/forward t nearly flat (±5 cm ≤ 0.04 px) |
| W4 | Dec 30 | AI Build (Tue's block, done Wed) | | W4-D1, W4-D3 | | | – | User wrote `SampleBilinear`, `ApplyLeftIncrement`, `EdgeResidual` (+ LM guards); agent wrote the LM loop on request. Diagnosis: single 20 px cap biased (texture attraction; starting at published drifted to 0.9° / 17 cm); coarse-to-fine caps 40→20→10→5 fixed rotation. Result from 3°/10 cm: **0.28° / 8.8 cm**, same from all starts; residual z +8.3 cm suspected time offset → W4-D2. Synthetic test scene made KITTI-like (old scene's own minimum was 3.7 cm off) |

---

## Datasets

| Phase | Dataset | Why | Size / note |
|---|---|---|---|
| 1 | **EuRoC MAV** (Machine Hall 01–03) | 200 Hz IMU + ground-truth 6-DoF poses; matches the 200 Hz design | ~1–2 GB per sequence, ASL CSV format |
| 2 | **KITTI** raw (synced+rectified) | LiDAR + camera + OXTS IMU, known extrinsics to perturb | Pick 2–3 drives (~5–20 GB) |
| 2 (alt) | **nuScenes mini** | 3D boxes for the GT exporter (W5) | ~4 GB. Avoid the full ~300 GB set |
| 3/5 | COCO / KITTI object | Detection model export & INT8 calibration set | INT8 calibration needs ~500–1000 representative images |
| 4 | Self-generated (Isaac Lab) | Exact ground truth, domain randomization | Stored on the cloud persistent volume |

Datasets live **outside** the repo (`~/datasets/` locally, `/data` on cloud) and are never committed. Check licenses: KITTI and nuScenes are non-commercial, which is fine for a portfolio but should be cited in READMEs.

**Media convention (all repos):** figures, GIFs and screenshots go in `docs/media/`, kept under ~10 MB each; longer videos are linked (e.g. GitHub release asset), not committed.

---

## Repo Topology *(✅ decided Dec 22)*

Phases 2–5 consume `ekf_core`. Recommended: **separate repo per phase** (default names in *Deliverables at a Glance*), consuming `ekf_core` via CMake `FetchContent` pinned to a git tag (`v0.2.0` at end of Phase 1). This keeps each repo a clean portfolio piece, keeps `ekf_core` on C++17 while Phase 3 uses C++20, and makes the dependency explicit.

---

## Phase 1 — EKF DevOps & C++17 Hardening

**Repo:** `ekf-fusion-engine` · **Exit tag:** `v0.2.0` · **Buffer:** none (Phase 2 holiday weeks absorb slip)

**Status snapshot (Dec 7):** scaffolding exists but nothing builds yet.
- Present: `AGENTS.md`, `docker/Dockerfile` (dev/builder/runtime stages), `.devcontainer/`, `.github/workflows/ci.yml`, `.clang-format`, `.clang-tidy`, `include/ekf_core/state_estimator.hpp` (API only), `tests/test_state_estimator.cpp`, `apps/main.cpp` (synthetic log only).
- **Missing:** `src/state_estimator.cpp`. `CMakeLists.txt` references it, so configure/build currently fails.
- Stray: `ransac_icp.cpp` at repo root is a W3 warmup stub. Move it out of the repo (e.g. a separate `warmups/` repo) so agents don't touch it.

### W1 · Dec 7 – Dec 12
- **Warmup:** 1D/3D Kalman update without `.inverse()`, ring buffer, RAII, `std::optional`
- **Tasks: AI Build (Tue Dec 8 / Thu Dec 10):**
  - Implement ESKF `Predict()` / `UpdateVision()` with `.ldlt()` solves, symmetrized (or Joseph-form) covariance update, `Status` returns
  - Verify the DevContainer builds and opens on the arm64 Mac; review `AGENTS.md` against the real code
  - Get the Debug + ASan/UBSan build clean
- **Tasks: Weekend Sprint (Sat Dec 12):**
  - EuRoC CSV reader in `apps/`; run the suite under sanitizers; Release latency run
  - AWS account setup (non-AI, 15 min)
- **Deliverables:**
  - [x] **W1-D1** `src/state_estimator.cpp`: working ESKF implementation. *Where:* `ekf-fusion-engine/src/`
  - [x] **W1-D2** Green Debug+sanitizer build and `ctest` in the `dev` container and in CI. *Where:* GitHub Actions run on `main`
  - [x] **W1-D3** `ekf_cli` replays a EuRoC sequence from CSV and prints the estimated trajectory. *Where:* `apps/`, usage in README
  - [x] **W1-D4** First p50/p99 latency row (host, build type, sequence). *Where:* `README.md` → `## Benchmarks`
  - [x] **W1-D5** AWS account (MFA, IAM user, Budgets alerts $50/$100/$150/$200) and G/VT quota requests (8 vCPU on-demand, 8 vCPU spot, us-east-1) submitted. *Where:* AWS console; request IDs noted in Token Log "Notes"
- **Done when:** fresh clone → `cmake` + `ctest` green in container; CI green on `main`; p99 < 50,000 ns; quota requests show "Pending" or "Approved".

### W2 · Dec 14 – Dec 19
- **Warmup:** Timestamp SE(3) interpolation queue, ring buffer, `std::optional`, `std::span`
- **Tasks: AI Build (Tue Dec 15 / Thu Dec 17):**
  - Harden out-of-order timestamp & NaN/Inf guards; add SE(3) pose interpolation query (needed by Phase 2 deskewing)
  - Enforce clang-tidy and clang-format in CI; add an informational Release benchmark job
  - Expand GoogleTest edge cases *(alt plan)*
- **Tasks: Weekend Sprint (Sat Dec 19):**
  - Verify slim runtime Docker build; MCAP export; Foxglove inspection vs EuRoC ground truth
  - `install()`/`export()` CMake targets; tag release
- **Deliverables:**
  - [x] **W2-D1** One GoogleTest case per `Status` path (`kOk`, `kOutOfOrderTimestamp`, `kInvalidMeasurement`, `kNumericalInstability`). *Where:* `tests/test_state_estimator.cpp`
  - [x] **W2-D2** SE(3) pose interpolation API + tests. *Where:* `include/ekf_core/`, `src/`, `tests/`
  - [x] **W2-D3** CI fails on format, tidy or sanitizer errors. *Where:* `.github/workflows/ci.yml`
  - [x] **W2-D4** `ekf_cli --mcap out.mcap` export + Foxglove screenshot of estimate vs ground truth. *Where:* `apps/`, `docs/media/foxglove_euroc.png`
  - [x] **W2-D5** `ekf_core` consumable via `find_package`/`FetchContent`; tag **`v0.2.0`** pushed. *Where:* `CMakeLists.txt`, GitHub tag
  - [x] **W2-D6** Repo-topology decision recorded. *Where:* Open Decisions table below
  - [x] **Phase 1 exit:** README has Benchmarks table, Foxglove screenshot, build/replay instructions
- **Done when:** all `Status` paths tested; CI enforces format + tidy + sanitizers; `v0.2.0` tagged; runtime image builds via `docker build --target runtime`.

## Phase 2 — Multi-Sensor Calibration & Ground Truth

**Repo:** `lidar-camera-calib` · **Exit tag:** `v0.1.0` · **Buffer:** the holiday weeks (W3–W4) run at **reduced scope**. If a week slips, the first cut is W5-D3.

### W3 · Dec 21 – Dec 26
- ⚠️ Thu Dec 24 (Christmas Eve) & Sat Dec 26: expect to skip or shorten. Plan W3 as one AI Build + one Sprint.
- **Warmup:** Kabsch SVD rigid alignment with reflection guard (det(R) = +1)
- **Tasks: AI Build:** create repo consuming `ekf_core v0.2.0`; KITTI raw loader; LiDAR motion deskewing using `ekf_core` interpolated poses
- **Tasks: Weekend Sprint (Sat Dec 26):** run deskewing on KITTI sequences and measure alignment
- **Deliverables:**
  - [x] **W3-D1** New repo building in CI with `ekf_core v0.2.0` via FetchContent. *Where:* `lidar-camera-calib`
  - [x] **W3-D2** Deskew module + unit test on a synthetic rotating scan. *Where:* `lidar-camera-calib/src/`, `tests/`
  - [x] **W3-D3** Before/after plane-fit residual numbers on ≥ 2 KITTI drives. *Where:* `README.md` → `## Results`
- **Done when:** deskewed scans show lower plane-fit RMS residual than raw on a known ground/wall patch, on every tested drive.

### W4 · Dec 28 – Jan 2
- ⚠️ Thu Dec 31 (New Year's Eve) & Sat Jan 2: same reduced-scope assumption.
- **Warmup:** 3-point RANSAC plane & line fitting from scratch (C++17)
- **Tasks: AI Build:** targetless camera–LiDAR extrinsic optimizer (edge alignment, plain Eigen LM on SE(3); Sophus/GTSAM dropped Dec 28, see `lidar-camera-calib` TECHNICALDOCUMENT §2.1)
- **Tasks: Weekend Sprint (Sat Jan 2):** RANSAC outlier filtering & temporal offset estimation (multi-agent worktree)
- **Deliverables:**
  - [x] **W4-D1** Extrinsic optimizer CLI: takes a KITTI drive + initial guess, outputs `T_camera_lidar`. *Where:* `lidar-camera-calib/apps/`
  - [ ] **W4-D2** RANSAC filtering + temporal offset estimate with tests. *Where:* `src/`, `tests/`
  - [x] **W4-D3** Single-trial recovery result vs KITTI's published extrinsic. *Where:* `README.md` → `## Results` *(Dec 30: 3° / 10 cm → 0.28° / 8.8 cm; translation 5 cm target not met, z bias handed to W4-D2)*
- **Done when:** from a perturbed start, the optimizer converges to KITTI's published extrinsic with reported rotation (°) and translation (cm) error.

### W5 · Jan 4 – Jan 9
- **Warmup:** Pinhole projection, radial/tangential distortion Jacobians
- **Tasks: AI Build:** ground-truth exporter projecting 3D boxes onto images; outlier rejection, temporal sync & `.mcap` export *(alt plan, first cut if behind)*
- **Tasks: Weekend Sprint (Sat Jan 9):** Monte-Carlo convergence study; MCAP logs; phase write-up; cloud prep
- **Deliverables:**
  - [ ] **W5-D1** GT exporter: 3D boxes → per-image 2D labels (JSON) + overlay images. *Where:* `lidar-camera-calib/apps/`, sample overlays in `docs/media/`
  - [ ] **W5-D2** Convergence study: ≥ 20 trials from ±5° / ±10 cm perturbations, with plot. *Where:* `docs/media/extrinsic_convergence.png`, `README.md`
  - [ ] **W5-D3** `.mcap` export of deskewed clouds + projections *(cut first if behind)*. *Where:* `apps/`
  - [ ] **W5-D4** Cloud readiness: quota approved, current g6 pricing confirmed, 15-min `g6.xlarge` smoke test (`nvidia-smi` + `docker run --gpus all`) passed and instance stopped. *Where:* Token Log "Notes"
  - [ ] **Phase 2 exit:** deskew before/after GIF + convergence plot in README; tag **`v0.1.0`**
- **Done when:** median error < 1 cm and < 0.5° across ≥ 20 trials, documented; W5-D4 passed.

## Phase 3 — C++20 TensorRT GPU Perception

**Repo:** `trt-perception` · **Exit tag:** `v0.1.0` · **Compute:** `g6.xlarge`. Stop the instance at the end of every block. **Buffer:** if behind, W8-D2 (voxel map) shrinks to detections-only back-projection.

### W6 · Jan 11 – Jan 16
- **Warmup:** 2D/3D bounding-box IoU & Non-Maximum Suppression
- **Tasks: AI Build:** `g6.xlarge` (Deep Learning Base GPU AMI, Ubuntu 22.04) + 200 GB gp3 at `/data` + Remote-SSH + idle auto-shutdown; CUDA 12 + TensorRT DevContainer (NGC `nvcr.io/nvidia/tensorrt`, `x86_64`); export the chosen PyTorch model to ONNX
- **Tasks: Weekend Sprint (Sat Jan 16):** serialize FP16/INT8 engines (INT8 with calibration set); baseline benchmark
- **Deliverables:**
  - [ ] **W6-D1** Cloud dev environment script/notes (launch, mount, connect, auto-shutdown). *Where:* `trt-perception/docs/cloud.md`
  - [ ] **W6-D2** GPU DevContainer. *Where:* `trt-perception/.devcontainer/`, `docker/`
  - [ ] **W6-D3** One command builds FP32/FP16/INT8 engines from ONNX (e.g. `make engines`). *Where:* `trt-perception/scripts/`
  - [ ] **W6-D4** Baseline latency per precision, with GPU, driver and TensorRT versions. *Where:* `README.md` → `## Benchmarks`
- **Done when:** a fresh instance + the command in W6-D3 reproduces all three engines; baseline numbers recorded.

### W7 · Jan 18 – Jan 23
- **Warmup:** Voxel hashing & 3D Bresenham raycasting
- **Tasks: AI Build:** zero-copy C++20 TensorRT FP16/INT8 wrapper (CUDA streams, pinned memory)
- **Tasks: Weekend Sprint (Sat Jan 23):** Nsight Systems trace of steady-state loop; p99 profiling
- **Deliverables:**
  - [ ] **W7-D1** C++20 inference wrapper library + tests. *Where:* `trt-perception/include/`, `src/`, `tests/`
  - [ ] **W7-D2** Nsight Systems trace summary (screenshot + note) showing no `cudaMalloc` after warmup. *Where:* `docs/media/nsys_steady_state.png`
  - [ ] **W7-D3** p50/p99 frame latency per precision. *Where:* `README.md` → `## Benchmarks`
- **Done when:** zero allocations in steady state; p99 < 15 ms on `g6.xlarge` (L4) for the FP16 engine.

### W8 · Jan 25 – Jan 30
- **Warmup:** A* / Dijkstra grid planner with custom priority queue
- **Tasks: AI Build:** back-project TensorRT depth/detections with `ekf_core` poses into a live 3D voxel map; benchmark p99
- **Tasks: Weekend Sprint (Sat Jan 30):** accuracy evaluation per precision; phase write-up
- **Deliverables:**
  - [ ] **W8-D1** FP32 vs FP16 vs INT8 table: accuracy (mAP or depth error), p50/p99, GPU, TRT version. *Where:* `README.md` → `## Benchmarks`
  - [ ] **W8-D2** Voxel-map demo GIF from a replayed sequence. *Where:* `docs/media/voxel_map.gif`
  - [ ] **Phase 3 exit:** tag **`v0.1.0`**
- **Done when:** README table is complete and every number is reproducible from a documented command.

## Phase 4 — Isaac Lab Sim-to-Real & 3DGS

**Repo:** `sim2real-eval` · **Exit tag:** `v0.1.0` · **Compute:** `g6.2xlarge` (L4, 32 GB RAM). Isaac Sim needs RTX-class GPUs and more than 16 GB of RAM; pull its ~20+ GB container to `/data` once in W9. **Buffer:** if behind, W11 uses an existing public scene for 3DGS instead of a recorded one.

### W9 · Feb 1 – Feb 6
- **Warmup:** Thread-safe producer–consumer sensor queue (mutex + condition variable)
- **Tasks: AI Build:** headless stereo + IMU simulation in Isaac Lab (fallback: MuJoCo, which also runs on the Mac)
- **Tasks: Weekend Sprint (Sat Feb 6):** domain-randomized trajectories with exact ground truth
- **Deliverables:**
  - [ ] **W9-D1** Headless sim scene + launch script. *Where:* `sim2real-eval/sim/`
  - [ ] **W9-D2** Generator producing ≥ 5 randomized sequences (IMU + stereo + GT poses) in the EuRoC-style format `ekf_cli` reads. *Where:* `sim2real-eval/scripts/`, outputs on `/data`
- **Done when:** `ekf_cli` replays a generated sequence without modification.

### W10 · Feb 8 – Feb 13
- **Warmup:** Fixed-size memory pool / arena allocator without heap calls
- **Tasks: AI Build:** run `ekf_core` + Phase 3 perception closed-loop on sim streams
- **Tasks: Weekend Sprint (Sat Feb 13):** automated ATE/RPE (e.g. `evo`) and perception recall under degraded lighting
- **Deliverables:**
  - [ ] **W10-D1** Closed-loop runner (EKF + TensorRT perception on sim data). *Where:* `sim2real-eval/apps/`
  - [ ] **W10-D2** One-command evaluation report: ATE/RPE + recall at ≥ 2 lighting levels. *Where:* `scripts/evaluate.sh` → `docs/report.md`
- **Done when:** running W10-D2 on a fresh sequence regenerates the report end-to-end.

### W11 · Feb 15 – Feb 20
- **Warmup:** 30-min timed CoderPad-style C++17/Eigen problems
- **Tasks: AI Build:** train nerfstudio `gsplat` 3D Gaussian Splatting on recorded scenes
- **Tasks: Weekend Sprint (Sat Feb 20):** novel-view fly-through; PSNR/SSIM; phase write-up
- **Deliverables:**
  - [ ] **W11-D1** Reproducible 3DGS training config + command. *Where:* `sim2real-eval/splat/`
  - [ ] **W11-D2** PSNR/SSIM on held-out views. *Where:* `README.md` → `## Results`
  - [ ] **W11-D3** Fly-through video (GIF preview in repo, full video as release asset). *Where:* `docs/media/flythrough.gif`
  - [ ] **Phase 4 exit:** ATE/RPE report + fly-through in README; tag **`v0.1.0`**
- **Done when:** PSNR/SSIM reported on views excluded from training.

## Phase 5 — Deep Learning & Neural Networks

**Repo:** `vision-training` · **Exit tag:** `v0.1.0` · **Compute:** `g6.xlarge` (on-demand interactive, spot overnight). **Python env:** pinned via `uv` or conda lockfile + NGC PyTorch container so training and TensorRT export share one CUDA version. Long runs launch at the end of a block and are checked at the next one. **Buffer:** if behind, W14 drops the auto-labeling sprint (W14-D2).

### W12 · Feb 22 – Feb 27 — PyTorch Foundations
- **Warmup:** NumPy forward/backward pass for 2-layer MLP & 2D conv from scratch
- **Tasks: AI Build:** reproducible training harness (DataLoader, AMP, seeding, W&B/TensorBoard)
- **Tasks: Weekend Sprint (Sat Feb 27):** train a multi-task backbone (ResNet/ConvNeXt) on KITTI/nuScenes; Jetson decision
- **Deliverables:**
  - [ ] **W12-D1** Training harness with config files and resume-from-checkpoint (spot-safe). *Where:* `vision-training/train/`
  - [ ] **W12-D2** Trained backbone checkpoint + metrics. *Where:* `/data/checkpoints/`, metrics in `README.md`
  - [ ] **W12-D3** Jetson yes/no recorded. *Where:* Open Decisions table
- **Done when:** two runs with the same seed match within a stated tolerance; a spot interruption resumes cleanly.

### W13 · Mar 1 – Mar 6 — Vision Transformers & Attention
- **Warmup:** Scaled dot-product & multi-head self-attention in pure NumPy
- **Tasks: AI Build:** fine-tune a ViT (DINOv2 / Swin) for segmentation or depth
- **Tasks: Weekend Sprint (Sat Mar 6):** visualize patch embeddings & attention maps
- **Deliverables:**
  - [ ] **W13-D1** Fine-tuned ViT + comparison vs frozen-backbone baseline. *Where:* `README.md` → `## Results`
  - [ ] **W13-D2** Attention-map and embedding figures (≥ 3 scenes). *Where:* `docs/media/attention_*.png`
- **Done when:** fine-tuned model beats the frozen baseline on a held-out split.

### W14 · Mar 8 – Mar 13 — 3D Perception & Multimodal VLMs
- **Warmup:** Rotated 3D box IoU, AP curve, Hungarian matching
- **Tasks: AI Build:** train/fine-tune a 3D detector (BEV / PointPillars) **or** LoRA-adapt a VLM (pick by Mar 8)
- **Tasks: Weekend Sprint (Sat Mar 13):** foundation-model auto-labeling pipeline
- **Deliverables:**
  - [ ] **W14-D1** Chosen model trained with eval metrics (3D AP or VLM task metric). *Where:* `README.md` → `## Results`
  - [ ] **W14-D2** Auto-labeling pipeline scored against W5-D1 labels (precision/recall). *Where:* `vision-training/autolabel/` *(cut first if behind)*
- **Done when:** W14-D1 metrics reported on a held-out split; W14-D2 precision/recall reported or explicitly cut.

### W15 · Mar 15 – Mar 20 — Training → TensorRT Pipeline
- **Warmup:** PyTorch broadcasting, `einsum` & shape-bug drills
- **Tasks: AI Build:** export the newly trained model through the Phase 3 TensorRT C++ wrapper
- **Tasks: Weekend Sprint (Sat Mar 20):** end-to-end accuracy & latency benchmark; phase write-up; cloud teardown
- **Deliverables:**
  - [ ] **W15-D1** Export pipeline: checkpoint → ONNX → TRT engine → `trt-perception` wrapper. *Where:* `vision-training/export/`
  - [ ] **W15-D2** Table: PyTorch vs TRT FP16 (vs INT8) accuracy and p50/p99 on `g6.xlarge` (+ Jetson if chosen). *Where:* `README.md` → `## Benchmarks`
  - [ ] **W15-D3** Cloud teardown: needed artifacts copied off, instances terminated, EBS volume deleted, AWS bill trending to $0/day. *Where:* Token Log "Notes"
  - [ ] **Phase 5 exit:** tag **`v0.1.0`**
- **Done when:** accuracy drop PyTorch → TRT FP16 is quantified; AWS Cost Explorer shows no running resources.

## Launch

### W16 · Mar 22 – Mar 27 — Resume, Portfolio & Mock Loops
- **Warmup:** Full 45-min timed mock screens (C++ geometry + PyTorch/NumPy tensor bugs)
- **Tasks: AI Build:** polish all five READMEs (deliverables already exist); overhaul resume keywords
- **Tasks: Weekend Sprint (Sat Mar 27):** finalize presentation; submit applications
- **Deliverables:**
  - [ ] **W16-D1** Each of the 5 repos has: one-paragraph summary, hero GIF/figure, Benchmarks/Results table, build instructions, tagged release. *Where:* each repo's `README.md`
  - [ ] **W16-D2** Updated resume (PDF) with a bullet and link per phase. *Where:* outside repos (personal docs)
  - [ ] **W16-D3** 15-min architecture deck covering the end-to-end pipeline (EKF → calibration → TRT → sim → training). *Where:* outside repos
  - [ ] **W16-D4** 10–15 applications submitted, tracked with date, company, role and link. *Where:* personal tracker
- **Done when:** all four W16 deliverables exist and at least one full mock loop is completed.

---

## Optional — Motion Planning & MPC *(not scheduled)*

> **Status (added Dec 23):** optional extra, placed after everything currently planned. It has no dates and does not change W1–W16, their deliverables or Launch. **Agents:** don't start or schedule this unless the owner asks.
>
> **Swap note:** if the owner wants it later, this can be exchanged for another planned piece or phase instead of being added on top. See *Swap options* below.

**Repo (default name):** `mpc-path-tracker` · **Exit tag:** `v0.1.0` · **Compute:** Mac (no GPU) · **Size:** about 2 weeks at the normal cadence

**Why:** 5 of the 11 best target reqs mention motion planning, trajectory optimization or MPC, and W1–W16 only touch it in the W8 A* warmup.

**Scope:** a C++17 controller that steers a simulated car along a path while respecting steering, steering-rate and acceleration limits. The controller predicts with a kinematic bicycle model; the simulator uses a more realistic dynamic bicycle model. `mpc_core` follows the same rules as `ekf_core`: no ROS or file I/O in the core, `Status` returns, no `.inverse()`, no heap allocation per control step after setup.

- **Warmups:** finite-horizon LQR by backward Riccati recursion; cubic spline path with closest-point query
- **Core deliverables (week 1):**
  - [ ] **MPC-D1** Vehicle models + simulator, with tests checking the analytic Jacobians against finite differences
  - [ ] **MPC-D2** `mpc_core` controller: constrained quadratic program (QP) solved with OSQP, returning a `Status` when infeasible
  - [ ] **MPC-D3** One reference QP solved in both C++ and MATLAB (`quadprog`), with the comparison saved
  - [ ] **MPC-D4** CLI that runs a double lane change and writes a CSV log
- **Extended deliverables (week 2):**
  - [ ] **MPC-D5** Table: MPC vs pure pursuit (lateral error, limit violations) plus p50/p99 solve time
  - [ ] **MPC-D6** Obstacle case: steer around a parked car, with GIF
  - [ ] **MPC-D7** Estimator in the loop: tracking with `ekf_core` estimates vs true state *(cut first)*
- **Done when:** on the double lane change at 10 m/s, RMS lateral error < 0.20 m with zero limit violations; p99 solve time < 10 ms at a 20-step horizon *(starting targets; revise after the first baseline)*.

**Swap options:**

| Swap out | What you give up | Effect on the rest |
|---|---|---|
| **W11** (3D Gaussian Splatting): easiest swap | Splat training, PSNR/SSIM, fly-through video | Nothing later depends on it. One week, so it fits MPC-D1 – D4 only. The Phase 4 exit and headline need rewording |
| **W14** (3D detector or VLM, auto-labeling) | 3D perception / VLM experience, which the robot ML reqs value | W15 would export the W12 or W13 model instead. One week, so MPC-D1 – D4 only |
| **W11 + W14** | Both of the above | Room for all of MPC-D1 – D7 |

Avoid swapping out Phase 2 or Phase 3: later phases use their outputs, and the target reqs ask for calibration and CUDA.

---

## Optional — Hand-Written CUDA Kernels *(not scheduled)*

> **Status (added Dec 23):** optional extra, placed after everything currently planned. It has no dates and does not change W1–W16, their deliverables or Launch. **Agents:** don't start or schedule this unless the owner asks.
>
> **Swap note:** if the owner wants it later, this can be exchanged for another planned piece or phase instead of being added on top. See *Swap options* below.

**Repo (default name):** `cuda-kernels` · **Exit tag:** `v0.1.0` · **Needs first:** W6–W7 (GPU dev environment and TensorRT wrapper) · **Compute:** `g6.xlarge`, roughly 10–15 h (~$8–12 on-demand) · **Size:** about 2 weeks at the normal cadence; week 1 stands alone

**Why:** 5 of the 11 best target reqs ask for CUDA / GPU programming, and it is the way into GPU and AI inference roles. Phase 3 runs models through TensorRT but never has the owner write a kernel.

**Scope:** two kernels the perception pipeline could use, each tested against a plain CPU version and timed against an NVIDIA library. Kernel 1 is image preprocessing (resize + normalize), a good first kernel because every pixel is independent. Kernel 2 is LiDAR voxel downsampling, which is harder because many points land in the same voxel. The point is learning, so the owner writes the kernel code; agents can help with build files, tests, benchmark scripts and review.

- **Warmups:** SAXPY kernel with a correct timing harness (`cudaEvent`, warmup runs); parallel reduction and prefix sum
- **Core deliverables (week 1):**
  - [ ] **CUDA-D1** CMake + CUDA repo with a CPU reference for kernel 1 and GPU-vs-CPU tests
  - [ ] **CUDA-D2** Kernel 1: bilinear resize + normalize, uint8 HWC to float CHW, no allocation per frame
  - [ ] **CUDA-D3** Table: CPU vs own kernel vs NVIDIA NPP, p50/p99, with and without host-to-GPU copy time
  - [ ] **CUDA-D4** Nsight Compute profile, one change made because of it, and before/after numbers
- **Extended deliverables (week 2):**
  - [ ] **CUDA-D5** Kernel 2: voxel-grid downsampling of a KITTI scan, tested against a CPU reference and timed against a Thrust version
  - [ ] **CUDA-D6** Kernel 1 feeding the `trt-perception` wrapper on the GPU, with end-to-end frame latency before and after *(cut first)*
- **Done when:** outputs match the CPU reference within a stated tolerance; every number is reproducible from a documented command; the README explains where the kernel wins or loses against the library, and why. Beating NPP is not required.

**Swap options:**

| Swap out | What you give up | Effect on the rest |
|---|---|---|
| **W11** (3D Gaussian Splatting): easiest swap | Splat training, PSNR/SSIM, fly-through video | Nothing later depends on it. One week, so CUDA-D1 – D4 only. The Phase 4 exit and headline need rewording |
| **W14** (3D detector or VLM, auto-labeling) | 3D perception / VLM experience | W15 would export the W12 or W13 model instead. One week, so CUDA-D1 – D4 only |
| **W11 + W14** | Both of the above | Room for all of CUDA-D1 – D6, or week 1 of this and week 1 of the MPC project |

Each week can only be swapped once, so W11 or W14 goes to either this or the MPC project. If only one gets done, pick this one for the GPU / AI inference path and MPC for the planning / controls path. Don't swap out Phase 3: this project builds on it.

---

## Optional — Weekly Timed C++ Problems *(not scheduled)*

> **Status (added Dec 23):** optional extra. It does not change W1–W16, their warmups, deliverables or Launch. **Agents:** don't start or schedule this unless the owner asks, and never solve these problems for the owner.

**Why:** coding interviews are the biggest risk while C++ is rusty. The plan already has timed practice in the W11 and W16 warmups; this would spread it out from about February.

**Format:** one problem a week, 30 min growing to 45, bare editor, no AI, talking out loud. Afterwards, compile with `-Wall -Wextra -Wpedantic -Werror` and sanitizers, then note what went wrong.

**Problem types:**
- **Robotics C++:** ring buffer, timestamped interpolation, 2D/3D box IoU, nearest neighbor, RANSAC plane fit, Kalman update without `.inverse()`
- **General:** arrays and hash maps, two pointers, binary search, heaps, BFS / DFS, intervals
- **From memory:** rebuild `Predict()` and `UpdateVision()` from a blank file and explain each step

**Ways to fit it in (owner's choice):** an extra 30–45 min a week, or swap one of the five weekly warmups.

**Track:** date, problem, time taken, solved or not, what to review.

---

## Open Decisions

| Decision | Needed by | Default if undecided |
|---|---|---|
| ~~Claude plan type~~ | ✅ Decided Dec 7 | **Pro**: `/usage` is the primary gauge |
| Upgrade to Max if sprints keep hitting the 5h cap | End of W2 | Stay on Pro; drop sprints to 2 agents |
| ~~Cloud provider & GPU type~~ | ✅ Decided Dec 7 | **AWS EC2 G6 (L4), us-east-1**: see Environments & Compute |
| ~~Cloud budget cap~~ | ✅ Decided Dec 7 | **$200 total** via AWS Budgets alerts |
| ~~Repo topology & names (W2-D6)~~ | ✅ Decided Dec 22 | **Separate repo per phase**, each consuming `ekf_core` via `FetchContent` pinned to a tag (`v0.2.0` first). Names: `lidar-camera-calib`, `trt-perception`, `sim2real-eval`, `vision-training` |
| Phase 3 model (detector vs depth) | W6 | YOLO-class detector |
| W14 track (3D detector vs VLM LoRA) | Mar 8 | 3D detector (PointPillars) |
| Do the optional MPC project, and swap it for something? | Before W11 if swapping | Not scheduled; W1–W16 stay as planned |
| Do the optional CUDA kernel project, and swap it for something? | Before W11 if swapping | Not scheduled; W1–W16 stay as planned |
| Do the optional weekly timed C++ problems? | Any time | Not scheduled; W11 and W16 timed warmups stay as planned |
| Jetson for edge benchmark (W12-D3) | W12 Sprint | No (cloud-only numbers) |

---

> *(alt plan)* items come from a second, older 12-week calendar series that duplicates W1–W11 and treats W12 as Launch Week. The 16-week plan above is canonical.
