# ROADMAP

16-week development plan, **Mon Dec 7, 2026 → Sat Mar 27, 2027**, mirrored from the Google Calendar schedule (times are America/Denver).

**Agents:** scope work to the **current week's section only**. Phase 1 deliverables land in this repo (`ekf-fusion-engine`); later phases build on its `ekf_core` poses. All work follows the invariants in [AGENTS.md](AGENTS.md). No-AI Warmup items are the owner's solo practice. Never implement them, even if a warmup stub (e.g. `ransac_icp.cpp`) is visible in the tree.

---

## Weekly Cadence

| Block | When | Rules |
|---|---|---|
| **No-AI Warmup** (30 min) | Mon/Wed/Fri 7:00–7:30 PM · Tue/Thu 6:00–6:30 PM | Bare terminal/editor, autocomplete OFF, zero AI |
| **AI Build** (90 min) | Tue/Thu 6:30–8:00 PM | One-agent interactive session |
| **Weekend Sprint** (4 hr) | Sat 4:00–8:00 PM (or Sun 6:00–10:00 PM) | Multi-agent (2 by default, max 3 on Pro); separate `git worktree` for tests/CI |

**Session hygiene (applies to every AI block):**
- Start each block with a fresh session and point the agent at this week's section; end it by ticking boxes here and committing.
- Every week ends with a **Done when** check. If it fails, the item rolls into the phase's buffer, not into the next week's AI Build.

## Phase Overview

| Phase | Weeks | Dates | Theme | Compute | Phase exit artifact |
|---|---|---|---|---|---|
| 1 | W1–W2 | Dec 7 – Dec 19 | EKF DevOps & C++17 Hardening | Mac (local Docker) | Green CI, p50/p99 table, Foxglove screenshot |
| 2 | W3–W5 | Dec 21 – Jan 9 | Multi-Sensor Calibration & Ground Truth | Mac | Deskew before/after GIF, extrinsic convergence plot |
| 3 | W6–W8 | Jan 11 – Jan 30 | C++20 TensorRT GPU Perception | **Cloud GPU** | FP32/FP16/INT8 accuracy & latency table |
| 4 | W9–W11 | Feb 1 – Feb 20 | Isaac Lab Sim-to-Real & 3DGS | **Cloud GPU (RTX-class)** | ATE/RPE report, 3DGS fly-through video |
| 5 | W12–W15 | Feb 22 – Mar 20 | Deep Learning, ViTs, 3D Perception & Training→TensorRT | **Cloud GPU** | Training→engine benchmark table, attention-map figures |
| Launch | W16 | Mar 22 – Mar 27 | Resume, Portfolio & Mock Loops | Mac | Deck, resume, applications |

**Portfolio rule:** each phase's exit artifact (README section + GIF/plot) is produced in that phase's final Weekend Sprint, not saved for W16. W16 only polishes.

---

## Environments & Compute

### Local: Apple M4 Pro (arm64, 24 GB)
- Phases 1–2 and W16. Docker images build as `linux/arm64`; CI (GitHub `ubuntu-22.04`) is `x86_64`. Both must stay green.
- **Benchmark reference:** the official p50/p99 numbers for `ekf_core` are measured in the Release build inside the `dev` container on this Mac, and the README states the host. CI numbers are informational only (shared runners are noisy).

### Cloud GPU (Phases 3–5)
Yes, all GPU work runs on rented NVIDIA GPUs. Constraints that drive provider choice:

1. **Pick a full VM, not a container pod.** The workflow depends on Docker + DevContainers + NVIDIA Container Toolkit. Pod-style services (RunPod pods, Vast containers) run *you inside* a container and generally can't run Docker. Use a VM provider: AWS EC2 (g6 = L4, g6e = L40S), GCP (L4), Lambda Cloud, or NVIDIA Brev. Connect with VS Code **Remote-SSH**, then "Reopen in Container".
2. **Isaac Lab / Isaac Sim needs an RTX-class GPU** (ray-tracing cores): L4, L40S, A10G, RTX A6000/4090/5090. **A100/H100 won't run Isaac Sim.** They're fine for Phase 5 training only.
3. **TensorRT engines are GPU-specific.** An engine serialized on an L4 won't load on an A10G. Pick **one** GPU type for all Phase 3/5 benchmarks and record it in the README; rebuild engines from ONNX on any other GPU.
4. **Storage persists, instances don't.** Keep datasets, checkpoints and engines on a persistent volume (EBS / persistent disk / Lambda filesystem). Stop the instance at the end of every block. A forgotten instance is the single biggest cost risk.

**✅ Decision (Dec 7): AWS EC2 G6, us-east-1.**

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

| Week | Date | Block | 5h % used (end) | 7d % used (end) | Cloud GPU h / $ | Notes |
|---|---|---|---|---|---|
| W1 | Dec 8 | AI Build | | | – | |
| W1 | Dec 10 | AI Build | | | – | |
| W1 | Dec 12 | Sprint | | | – | |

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

---

## Repo Topology *(decide by W2 Sprint)*

Phases 2–4 consume `ekf_core`. Recommended: **separate repo per phase**, consuming `ekf_core` via CMake `FetchContent` pinned to a git tag (e.g. `ekf_core v0.2.0` at end of Phase 1). This keeps each repo a clean portfolio piece, keeps `ekf_core` on C++17 while Phase 3 uses C++20, and makes the dependency explicit.

- [ ] Add `install()`/`export()` targets so `ekf_core` is consumable (W2)
- [ ] Tag `v0.2.0` at Phase 1 exit (W2 Sprint)

---

## Phase 1 — EKF DevOps & C++17 Hardening

**Status snapshot (Dec 7):** scaffolding exists but nothing builds yet.
- Present: `AGENTS.md`, `docker/Dockerfile` (dev/builder/runtime stages), `.devcontainer/`, `.github/workflows/ci.yml`, `.clang-format`, `.clang-tidy`, `include/ekf_core/state_estimator.hpp` (API only), `tests/test_state_estimator.cpp`, `apps/main.cpp` (synthetic log only).
- **Missing:** `src/state_estimator.cpp`. `CMakeLists.txt` references it, so configure/build currently fails.
- Stray: `ransac_icp.cpp` at repo root is a W3 warmup stub. Move it out of the repo (e.g. a separate `warmups/` repo) so agents don't touch it.

### W1 · Dec 7 – Dec 12
- **Warmup:** 1D/3D Kalman update without `.inverse()`, ring buffer, RAII, `std::optional`
- **AI Build (Tue Dec 8 / Thu Dec 10):**
  - [ ] Implement `src/state_estimator.cpp`: ESKF `Predict()` / `UpdateVision()` with `.ldlt()` solves, Joseph-form or symmetrized covariance update, `Status` returns
  - [ ] Verify DevContainer builds and opens on arm64 Mac *(file exists, not yet verified)*
  - [ ] Review `AGENTS.md` against the real code *(exists)*
  - [ ] Debug + ASan/UBSan build clean; `ctest` green
- **Weekend Sprint (Sat Dec 12):**
  - [ ] Replay CLI: EuRoC CSV reader in `apps/` (MCAP writer can follow in W2)
  - [ ] Run GoogleTest suite under sanitizers
  - [ ] Log p50/p99 latency (Release, in container, on Mac) into README
  - [ ] **AWS setup (15 min, non-AI):** create account + MFA, IAM user, AWS Budgets alerts, and request **Service Quotas → EC2 → "Running On-Demand G and VT instances" = 8 vCPUs** and **"All G and VT Spot Instance Requests" = 8 vCPUs** in us-east-1 (approval can take days)
- **Done when:** fresh clone → `cmake` + `ctest` green in container; CI green on push; README has a first p50/p99 row; p99 < 50,000 ns.

### W2 · Dec 14 – Dec 19
- **Warmup:** Timestamp SE(3) interpolation queue, ring buffer, `std::optional`, `std::span`
- **AI Build (Tue Dec 15 / Thu Dec 17):**
  - [ ] Harden out-of-order timestamp & NaN/Inf guards (tests for each `Status` path)
  - [ ] Add SE(3) pose interpolation query (needed by Phase 2 deskewing)
  - [ ] Enforce clang-tidy in CI (fail on warnings)
  - [ ] Finalize CI: add clang-format check and Release benchmark job (informational)
  - [ ] Expand GoogleTest edge cases *(alt plan)*
- **Weekend Sprint (Sat Dec 19):**
  - [ ] Verify slim runtime Docker build (`--target runtime`)
  - [ ] MCAP export from replay CLI; inspect trajectory vs EuRoC ground truth in Foxglove Studio
  - [ ] `install()`/`export()` targets; tag `v0.2.0`
  - [ ] **Phase 1 exit artifact:** README benchmark table + Foxglove screenshot
- **Done when:** all `Status` paths tested; CI enforces format + tidy + sanitizers; `v0.2.0` tagged.

## Phase 2 — Multi-Sensor Calibration & Ground Truth

**Buffer:** the holiday weeks (W3–W4) are run at **reduced scope**. If a week slips, the cut line is W5's *(alt plan)* item.

### W3 · Dec 21 – Dec 26
- ⚠️ Thu Dec 24 (Christmas Eve) & Sat Dec 26: expect to skip or shorten. Plan W3 as one AI Build + one Sprint.
- **Warmup:** Kabsch SVD rigid alignment with reflection guard (det(R) = +1)
- **AI Build:**
  - [ ] New repo; consume `ekf_core v0.2.0` via FetchContent
  - [ ] LiDAR motion deskewing using Phase 1 interpolated SE(3) poses
  - [ ] Dataset pipeline setup (KITTI raw loader)
- **Weekend Sprint (Sat Dec 26):**
  - [ ] Test deskewing on KITTI sequences; verify point-cloud alignment
- **Done when:** deskewed vs raw point cloud shows measurably lower plane-fit residual on a known wall/ground patch.

### W4 · Dec 28 – Jan 2
- ⚠️ Thu Dec 31 (New Year's Eve) & Sat Jan 2: same reduced-scope assumption.
- **Warmup:** 3-point RANSAC plane & line fitting from scratch (C++17)
- **AI Build:**
  - [ ] Targetless camera–LiDAR extrinsic optimizer (Sophus/GTSAM on SE(3))
- **Weekend Sprint (Sat Jan 2):**
  - [ ] RANSAC filtering & temporal offset estimation (multi-agent worktree)
- **Done when:** optimizer recovers KITTI's published extrinsic from a perturbed start (report rotation/translation error).

### W5 · Jan 4 – Jan 9
- **Warmup:** Pinhole projection, radial/tangential distortion Jacobians
- **AI Build:**
  - [ ] Automated ground-truth exporter projecting 3D boxes onto images
  - [ ] Outlier rejection, temporal sync & `.mcap` Foxglove export *(alt plan, first cut if behind)*
- **Weekend Sprint (Sat Jan 9):**
  - [ ] Validate sub-cm convergence from perturbed extrinsics (±5°, ±10 cm, N≥20 trials)
  - [ ] Export MCAP logs
  - [ ] **Phase 2 exit artifact:** deskew GIF + convergence plot in README
  - [ ] **Cloud prep for W6:** confirm G-instance quota approved; confirm current g6 pricing; launch a `g6.xlarge` for 15 min to verify `nvidia-smi` + Docker GPU access, then stop it
- **Done when:** sub-cm / sub-0.5° median error across trials, documented.

## Phase 3 — C++20 TensorRT GPU Perception

**Compute:** cloud GPU VM (see Environments). Stop the instance at the end of every block.

### W6 · Jan 11 – Jan 16
- **Warmup:** 2D/3D bounding-box IoU & Non-Maximum Suppression
- **AI Build:**
  - [ ] `g6.xlarge` (Deep Learning Base GPU AMI, Ubuntu 22.04) + 200 GB gp3 volume at `/data` + Remote-SSH; idle auto-shutdown script
  - [ ] CUDA 12 + TensorRT DevContainer (base on NGC `nvcr.io/nvidia/tensorrt` image, `x86_64`)
  - [ ] Export PyTorch model to ONNX (pick model, e.g. YOLO-class detector or a depth net)
- **Weekend Sprint (Sat Jan 16):**
  - [ ] Serialize FP16/INT8 TensorRT engines (INT8 with calibration set); benchmark baseline inference
- **Done when:** engines build reproducibly from ONNX with one command; baseline latency recorded with GPU type.

### W7 · Jan 18 – Jan 23
- **Warmup:** Voxel hashing & 3D Bresenham raycasting
- **AI Build:**
  - [ ] Zero-copy C++20 TensorRT FP16/INT8 wrapper (CUDA streams, pinned memory)
- **Weekend Sprint (Sat Jan 23):**
  - [ ] Verify zero `cudaMalloc` in steady-state loop (Nsight Systems trace)
  - [ ] Profile p99 frame latency (< 15 ms)
- **Done when:** Nsight trace shows no allocations after warmup; p99 < 15 ms on the reference GPU.

### W8 · Jan 25 – Jan 30
- **Warmup:** A* / Dijkstra grid planner with custom priority queue
- **AI Build:**
  - [ ] Back-project TensorRT depth/detections with Phase 1 poses into live 3D voxel map; benchmark p99
- **Weekend Sprint (Sat Jan 30):**
  - [ ] **Phase 3 exit artifact:** FP32 vs FP16/INT8 accuracy & latency table in README
- **Done when:** README table states GPU, TensorRT version, precision, mAP/accuracy, p50/p99.

## Phase 4 — Isaac Lab Sim-to-Real & 3DGS

**Compute:** `g6.2xlarge` (L4, 32 GB RAM). Isaac Sim needs RTX-class GPUs (L4 qualifies; A100/H100 don't) and more than 16 GB of RAM. The Isaac Sim container is large (~20+ GB). Pull it once to the `/data` volume in W9.

### W9 · Feb 1 – Feb 6
- **Warmup:** Thread-safe producer–consumer sensor queue (mutex + condition variable)
- **AI Build:**
  - [ ] Headless stereo + IMU simulation in NVIDIA Isaac Lab (fallback: MuJoCo, which also runs on the Mac)
- **Weekend Sprint (Sat Feb 6):**
  - [ ] Domain-randomized synthetic trajectories with exact ground truth
- **Done when:** sim exports IMU + stereo + GT poses in the same format the Phase 1 replay CLI reads.

### W10 · Feb 8 – Feb 13
- **Warmup:** Fixed-size memory pool / arena allocator without heap calls
- **AI Build:**
  - [ ] Run Phase 1 EKF + Phase 3 TensorRT perception closed-loop on sim streams
- **Weekend Sprint (Sat Feb 13):**
  - [ ] Automated ATE/RPE drift (e.g. `evo`) & perception recall under degraded lighting
- **Done when:** one script reproduces the ATE/RPE + recall report from a sim run.

### W11 · Feb 15 – Feb 20
- **Warmup:** 30-min timed CoderPad-style C++17/Eigen problems
- **AI Build:**
  - [ ] Train nerfstudio `gsplat` 3D Gaussian Splatting on recorded scenes
- **Weekend Sprint (Sat Feb 20):**
  - [ ] Novel-view fly-through render; log PSNR/SSIM Sim-to-Real metrics
  - [ ] **Phase 4 exit artifact:** fly-through video + ATE/RPE report in README
- **Done when:** PSNR/SSIM reported on held-out views.

## Phase 5 — Deep Learning & Neural Networks

**Compute:** cloud GPU. **Python env:** pinned via `uv` or conda lockfile + NGC PyTorch container so training and TensorRT export share one CUDA version. Long runs launch at the end of a block and are checked at the next one; set the auto-shutdown to fire after the run finishes.

### W12 · Feb 22 – Feb 27 — PyTorch Foundations
- **Warmup:** NumPy forward/backward pass for 2-layer MLP & 2D conv from scratch
- **AI Build:**
  - [ ] Reproducible PyTorch training harness (DataLoader, AMP, seeding, W&B/TensorBoard)
- **Weekend Sprint (Sat Feb 27):**
  - [ ] Train multi-task vision backbone (ResNet/ConvNeXt) on KITTI/nuScenes
  - [ ] Decide Jetson yes/no for W15
- **Done when:** two runs with the same seed give matching metrics (within tolerance).

### W13 · Mar 1 – Mar 6 — Vision Transformers & Attention
- **Warmup:** Scaled dot-product & multi-head self-attention in pure NumPy
- **AI Build:**
  - [ ] Fine-tune a ViT (DINOv2 / Swin) for segmentation or depth
- **Weekend Sprint (Sat Mar 6):**
  - [ ] Visualize patch embeddings & attention maps on driving/robotics scenes
- **Done when:** fine-tuned model beats frozen-backbone baseline on a held-out split.

### W14 · Mar 8 – Mar 13 — 3D Perception & Multimodal VLMs
- **Warmup:** Rotated 3D box IoU, AP curve, Hungarian matching
- **AI Build:**
  - [ ] Train/fine-tune 3D detector (BEV / PointPillars) **or** LoRA-adapt a VLM (pick one by Mar 8)
- **Weekend Sprint (Sat Mar 13):**
  - [ ] Foundation-model auto-labeling pipeline for ground truth
- **Done when:** auto-labels evaluated against W5 GT exporter labels (precision/recall).

### W15 · Mar 15 – Mar 20 — Training → TensorRT Pipeline
- **Warmup:** PyTorch broadcasting, `einsum` & shape-bug drills
- **AI Build:**
  - [ ] Export newly trained PyTorch model through the Phase 3 TensorRT C++ engine
- **Weekend Sprint (Sat Mar 20):**
  - [ ] Benchmark end-to-end training→edge accuracy & p99 latency (cloud GPU, plus Jetson if chosen)
  - [ ] **Phase 5 exit artifact:** training→engine table + attention-map figures in README
  - [ ] **Tear down cloud:** snapshot what's needed, delete instances & volumes
- **Done when:** accuracy drop PyTorch → TensorRT FP16 is quantified; cloud billing is at $0/day.

## Launch

### W16 · Mar 22 – Mar 27 — Resume, Portfolio & Mock Loops
- **Warmup:** Full 45-min timed mock screens (C++ geometry + PyTorch/NumPy tensor bugs)
- **AI Build:**
  - [ ] Polish all GitHub READMEs (artifacts already exist from each phase exit)
  - [ ] Overhaul resume keywords
- **Weekend Sprint (Sat Mar 27):**
  - [ ] Finalize 15-min architecture presentation deck
  - [ ] Apply to 10–15 remote reqs

---

## Open Decisions

| Decision | Needed by | Default if undecided |
|---|---|---|
| ~~Claude plan type~~ | ✅ Decided Dec 7 | **Pro**: `/usage` is the primary gauge |
| Upgrade to Max if sprints keep hitting the 5h cap | End of W2 | Stay on Pro; drop sprints to 2 agents |
| ~~Cloud provider & GPU type~~ | ✅ Decided Dec 7 | **AWS EC2 G6 (L4), us-east-1**: see Environments & Compute |
| ~~Cloud budget cap~~ | ✅ Decided Dec 7 | **$200 total** via AWS Budgets alerts |
| Repo topology | W2 Sprint | Separate repos + FetchContent |
| Phase 3 model (detector vs depth) | W6 | YOLO-class detector |
| W14 track (3D detector vs VLM LoRA) | Mar 8 | 3D detector (PointPillars) |
| Jetson for edge benchmark | W12 Sprint | No (cloud-only numbers) |

---

> *(alt plan)* items come from a second, older 12-week calendar series that duplicates W1–W11 and treats W12 as Launch Week. The 16-week plan above is canonical.
