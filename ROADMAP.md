# ROADMAP

16-week development plan, **Mon Dec 7, 2026 → Sat Mar 27, 2027**, mirrored from the Google Calendar schedule (times are America/Denver).

**Goal (updated Dec 30):** by Mar 27, be a credible candidate for **three kinds of role: perception (tracking, sensor fusion, localization), autonomy, and simulation**, favoring high pay and remote or hybrid work. The later goal is GPU / AI inference software. Build the tracking, fusion and localization foundation first, study deep learning alongside it, then go heavy on deep learning after Mar 27.

**Two tracks run in parallel.** The scheduled weeks below are one. The [Hardware Track](#hardware-track--flatsat-with-event-camera) is the other. It uses extra hours only and never takes time from a scheduled block.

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
| 3 | `fusion-tracker` | `v0.1.0` | Camera + LiDAR multi-object tracker, tracking GIF, metrics table | HOTA/MOTA and ID switches reported on held-out KITTI sequences |
| 4 | `trt-perception` | `v0.1.0` | C++20 TensorRT wrapper feeding the tracker, FP32/FP16/INT8 accuracy & latency table | p99 frame < 15 ms on L4; zero steady-state `cudaMalloc` |
| 5 | `graph-localization` | `v0.1.0` | Visual front end + factor-graph localization, compared with `ekf_core` | ATE/RPE table: factor graph vs ESKF on ≥ 3 EuRoC sequences |
| 6 | `sim2real-eval` | `v0.1.0` | Simulated sequences with exact ground truth, evaluation report, MPC path-tracking demo | One script reproduces the report; MPC double lane change within limits |
| 7 | `vision-training` | `v0.1.0` | Own trained detector, deployed through TensorRT and the tracker | PyTorch → TRT FP16 accuracy drop quantified; p99 reported |
| Hardware | `flatsat-event-cam` | `v0.1.0` | Desktop FlatSat running `ekf_core` live, with event and frame cameras | Real-time loop delay, jitter and dropout behavior measured on real hardware |
| Launch | — | — | Three resume versions, 15-min deck, applications | 10–15 applications sent |

Phases were reordered on Dec 30, so phase numbers from 3 up differ from older notes. Week numbers and W1–W5 deliverable IDs did not change. New repo names are defaults (see Open Decisions).

### Which phase supports which role

| Role | Main evidence | Also supported by |
|---|---|---|
| **Perception: tracking, fusion, localization** | Phases 3 and 5 | Phases 2, 4, 7, Hardware |
| **Autonomy** | Phases 1, 5 and 6 (MPC) | Phase 3, Hardware |
| **Simulation** | Phase 6 | Hardware (hardware-in-the-loop) |
| **GPU / AI inference** *(later goal)* | Phase 4 | Phase 7, optional CUDA kernels |

Based on 47 perception postings checked Dec 30 (Bay Area-only and Anduril roles excluded): Python 34, C++ 31, fusion or state estimation 31, tracking 26, PyTorch 23, calibration 13. TensorRT was named in few of them; it stays at two weeks because it leads to the GPU goal. These are keyword counts, so treat them as a guide.

---

## System Architecture (Final Product)

How the repos fit together once all phases ship. Solid arrows = data flow; dotted arrows = library/API dependency (e.g. `ekf_core` consumed via `FetchContent`).

```mermaid
flowchart TB
    subgraph DATA["Datasets and inputs"]
        EUROC[("EuRoC MAV<br/>200 Hz IMU + stereo + GT poses")]
        KRAW[("KITTI raw<br/>LiDAR + camera + OXTS")]
        KTRK[("KITTI tracking / object<br/>labels")]
    end

    P1["Phase 1 · ekf-fusion-engine<br/>ekf_core ESKF + pose history"]
    P2["Phase 2 · lidar-camera-calib<br/>deskew + T_camera_lidar + 2D labels"]
    P3["Phase 3 · fusion-tracker<br/>multi-object tracker<br/>W6–W7"]
    P4["Phase 4 · trt-perception<br/>TensorRT C++ detector<br/>W8–W9"]
    P5["Phase 5 · graph-localization<br/>visual front end + factor graph<br/>W10–W11"]
    P6["Phase 6 · sim2real-eval<br/>simulated sequences + MPC<br/>W12–W13"]
    P7["Phase 7 · vision-training<br/>own detector in PyTorch<br/>W14–W15"]
    HW["Hardware · flatsat-event-cam<br/>Pi flight computer, IMU,<br/>event + frame camera"]
    LAUNCH["W16 launch<br/>3 resumes · deck · applications"]

    EUROC --> P1
    KRAW --> P2
    P1 -. "poses" .-> P2
    KTRK --> P3
    P2 -- "calibration method" --> P3
    P4 -- "live detections" --> P3
    EUROC --> P5
    P1 -. "ESKF baseline" .-> P5
    P6 -- "exact ground truth" --> P3
    P6 -- "exact ground truth" --> P5
    KTRK --> P7
    P7 -- "ONNX model" --> P4
    P1 -. "ekf_core live" .-> HW
    P3 --> LAUNCH
    P4 --> LAUNCH
    P5 --> LAUNCH
    P6 --> LAUNCH
    P7 --> LAUNCH
    HW --> LAUNCH
```

---

## Weekly Cadence

| Block | When | Rules |
|---|---|---|
| **No-AI Warmup: C++** (30 min) | Mon/Wed/Fri 7:00–7:30 PM | `dev/cpp-practice`: one new problem plus its redos. Zero AI |
| **No-AI Warmup: Python** (30 min) | Tue/Thu 6:00–6:30 PM | `dev/python-practice`: one new problem plus its redos. Zero AI |
| **AI Build** (90 min) | Tue/Thu 6:30–8:00 PM | One-agent interactive session |
| **Weekend Sprint** (4 hr) | Sat 4:00–8:00 PM (or Sun 6:00–10:00 PM) | Multi-agent (2 by default, max 3 on Pro); separate `git worktree` for tests/CI |

**Extra hours (not scheduled, owner's choice).** The blocks above total about 9.5 hours a week, and the scheduled deliverables are sized to fit them. Time beyond that goes here, in this order:
1. Finish the current week's deliverables
2. The [Hardware Track](#hardware-track--flatsat-with-event-camera)
3. The week's **Study** item and [reading](#weekly-reading) (computer vision math, then PyTorch)
4. The week's **Both languages** problem: solve it in Python first to get the idea right, then in C++
5. The week's **Stretch** item

**Optional blocks on the calendar:** Hardware, Mon/Wed 7:30–8:45 PM. Reading and study, Fri 7:30–8:30 PM. That brings a full week to about 13 hours. Skipping one never puts the schedule behind.

**Warmup note:** from W5, `cpp-practice` replaces the older per-week C++ warmups, and `python-practice` runs alongside it. At this pace they cover about 36 of 54 C++ problems and 22 of 29 Python problems by W16; the rest continue after launch.

**Session hygiene (applies to every AI block):**
- Start each block with a fresh session and name the deliverable IDs it targets (e.g. "W1 AI Build: W1-D1, W1-D2").
- End each block by ticking delivered items, committing, and filling the Token Log row.

## Phase Overview

| Phase | Weeks | Dates | Theme | Compute |
|---|---|---|---|---|
| 1 | W1–W2 | Dec 7 – Dec 19 | EKF DevOps & C++17 Hardening | Mac (local Docker) |
| 2 | W3–W5 | Dec 21 – Jan 9 | Multi-Sensor Calibration & Ground Truth | Mac |
| 3 | W6–W7 | Jan 11 – Jan 23 | Camera + LiDAR Multi-Object Tracking | Mac |
| 4 | W8–W9 | Jan 25 – Feb 6 | C++20 TensorRT GPU Perception | AWS `g6.xlarge` |
| 5 | W10–W11 | Feb 8 – Feb 20 | Visual-Inertial Localization with Factor Graphs | Mac |
| 6 | W12–W13 | Feb 22 – Mar 6 | Simulation & MPC | AWS `g6.2xlarge` (W12), Mac (W13) |
| 7 | W14–W15 | Mar 8 – Mar 20 | Deep Learning: Train and Deploy a Detector | AWS `g6.xlarge` (+ spot) |
| Launch | W16 | Mar 22 – Mar 27 | Resumes, Portfolio & Mock Loops | Mac |
| Hardware | parallel | Jan 4 – Mar 27 | FlatSat with Event Camera | Raspberry Pi 5 + Mac |

**Portfolio rule:** each phase's exit deliverable (README section + GIF/plot) is produced in that phase's final Weekend Sprint, not saved for W16. W16 only polishes.

---

## Weekly Reading

Updated Dec 30 from `careerPursuit27/books/book_list.rtf`, whose book PDFs are in the same folder. Short papers and guides come first; textbooks are used for the few pages that matter that week. All reading is extra time, in the optional Friday block.

**How to use it:** do **Read** (about an hour). Open **Go deeper** only if the week's work raises a question, or you enjoyed the topic. Page numbers are the ones printed on the page.

| Week | Read | Go deeper |
|---|---|---|
| W4 | *A micro Lie theory*, section II (pp. 2–9), if you haven't yet | Barfoot, *State Estimation for Robotics*, ch. 8 |
| W5 | Stanford CS231A [notes 1: camera models](https://web.stanford.edu/class/cs231a/course_notes/01-camera-models.pdf) (17 pp.) | Hartley & Zisserman: 6.1 (pp. 153–158) and 7.4, lens distortion (pp. 189–193) |
| W6 | [SORT](https://arxiv.org/abs/1602.00763) (5 pp.) and [AB3DMOT](https://arxiv.org/abs/2008.08063) (4 pp.), the two trackers closest to yours | *Probabilistic Robotics*: 3.2–3.3, Kalman filter and EKF (pp. 34–55); 7.7, multi-hypothesis tracking (pp. 179–181) |
| W7 | Stanford CS231A [notes 3: epipolar geometry](https://web.stanford.edu/class/cs231a/course_notes/03-epipolar-geometry.pdf) (14 pp.) and [HOTA](https://arxiv.org/abs/2009.07736) section 5 (pp. 6–8) | Hartley & Zisserman: 4.7, RANSAC (pp. 116–123); 9.1–9.2 (pp. 239–247) |
| W8 | [How TensorRT Works](https://docs.nvidia.com/deeplearning/tensorrt/latest/architecture/how-trt-works.html), [An Even Easier Introduction to CUDA](https://developer.nvidia.com/blog/even-easier-introduction-cuda/), and PyTorch's [Learn the Basics](https://docs.pytorch.org/tutorials/beginner/basics/intro.html) | *Programming Massively Parallel Processors*, ch. 3 (pp. 39–57) |
| W9 | TensorRT [quantized types](https://docs.nvidia.com/deeplearning/tensorrt/latest/inference-library/work-quantized-types.html) and [best practices](https://docs.nvidia.com/deeplearning/tensorrt/latest/performance/best-practices.html) | *Programming Massively Parallel Processors*, ch. 5, memory (pp. 77–93); *Dive into Deep Learning*, numerical formats (pp. 293–304) |
| W10 | [Factor Graphs and GTSAM](https://gtsam.org/tutorials/intro.html) | [*Factor Graphs for Robot Perception*](https://www.cs.cmu.edu/~kaess/pub/Dellaert17fnt.pdf), ch. 2 (pp. 17–28); [IMU preintegration](https://arxiv.org/abs/1512.02363), section VI |
| W11 | Zhang & Scaramuzza, *A Tutorial on Quantitative Trajectory Evaluation* (linked from [their toolbox](https://github.com/uzh-rpg/rpg_trajectory_evaluation)) | Barfoot, start of ch. 5 (from p. 171), on whether an estimator's stated uncertainty can be trusted |
| W12 | [Domain Randomization](https://arxiv.org/abs/1703.06907) (8 pp.) | Prince, *Understanding Deep Learning*, ch. 5, loss functions (pp. 56–72) |
| W13 | OSQP's [MPC example](https://osqp.org/docs/examples/mpc.html) and *Underactuated Robotics*, [ch. 8, LQR](https://underactuated.mit.edu/lqr.html): basic derivation, finite-horizon LQR and the discrete-time section | The rest of that chapter |
| W14 | Karpathy, [A Recipe for Training Neural Networks](https://karpathy.github.io/2019/04/25/recipe/) | Prince: ch. 10, convolutional networks (pp. 161–179); 11.2, residual connections (pp. 189–192) |
| W15 | Prince, ch. 12: attention (pp. 207–215) and transformers for images (pp. 228–232) | *Dive into Deep Learning*, reproducibility (pp. 329–340) |
| W16 | No new reading. Reread your own READMEs and be ready to explain every number | *Effective Modern C++*, Items 18–21 and 23, as interview review |

**Alongside the C++ problems:** *Effective Modern C++* Items 18–21 (smart pointers) and 23 (move) when you reach `cpp-practice` level 4. *C++ Concurrency in Action* 3.2 and 4.1 (pp. 40–64, 73–81) when you reach level 7.

**Alongside the hardware:** Solà's error-state Kalman filter paper, sections 5–6 (pp. 52–65), before HW-D3. [Event-based Vision: A Survey](https://arxiv.org/abs/1904.08405), sections 1–3 (pp. 1–10), before HW-D5.

**Skip:** the hardware chapters of *Programming Massively Parallel Processors*. Your copy is the first edition, so its GPU specifications are out of date; the basic model still holds. Most of Hartley & Zisserman after ch. 12 isn't needed here.

---

## Environments & Compute

### Local: Apple M4 Pro (arm64, 24 GB)
- Phases 1–3, Phase 5, W13 and W16. Docker images build as `linux/arm64`; CI (GitHub `ubuntu-22.04`) is `x86_64`. Both must stay green.
- **Benchmark reference:** the official p50/p99 numbers for `ekf_core` are measured in the Release build inside the `dev` container on this Mac, and the README states the host. CI numbers are informational only (shared runners are noisy).

### Cloud GPU (Phases 4, 6 and 7)
**Is AWS still needed? Yes.** TensorRT and CUDA need an NVIDIA GPU, and Isaac Lab needs an RTX-class one. The Mac has neither. The first use moved from Jan 11 to **Jan 25**, so keep the quotas and budget alerts, and **leave nothing running until W7-D4**. Quotas cost nothing. A running instance or a leftover EBS volume does.

All GPU work runs on rented NVIDIA GPUs. Constraints that drove the provider choice:

1. **A full VM, not a container pod.** The workflow depends on Docker + DevContainers + NVIDIA Container Toolkit. Pod-style services (RunPod pods, Vast containers) run *you inside* a container and generally can't run Docker. Connect with VS Code **Remote-SSH**, then "Reopen in Container".
2. **Isaac Lab / Isaac Sim needs an RTX-class GPU** (ray-tracing cores): L4, L40S, A10G, RTX A6000/4090/5090. **A100/H100 won't run Isaac Sim.**
3. **TensorRT engines are GPU-specific.** An engine serialized on an L4 won't load on an A10G. One GPU type is used for all Phase 4/7 benchmarks; rebuild engines from ONNX on any other GPU.
4. **Storage persists, instances don't.** Datasets, checkpoints and engines live on a persistent volume. Stop the instance at the end of every block. A forgotten instance is the single biggest cost risk.

**✅ Decision (Dec 7): AWS EC2 G6, us-east-1.** *Update Dec 21: the AWS projects console pinned the project to **us-east-2 (Ohio)**; quotas were requested there. G6 instances and L4 GPUs are the same in both regions.*

| Use | Instance | GPU | vCPU / RAM | Pricing mode |
|---|---|---|---|---|
| Phase 4 & 7 interactive blocks (**reference GPU** for all TensorRT benchmarks) | `g6.xlarge` | 1× L4 24 GB | 4 / 16 GB | On-demand (~$0.80/h) |
| Phase 6 Isaac Sim / Isaac Lab (W12) | `g6.2xlarge` | 1× L4 24 GB | 8 / 32 GB | On-demand (~$0.98/h). 16 GB RAM is too tight for Isaac Sim |
| Phase 7 unattended overnight training | `g6.xlarge` | 1× L4 | 4 / 16 GB | **Spot** (~$0.30–0.40/h). Must checkpoint; spot can be reclaimed with 2 min notice |
| Escalation only if a W14–W15 run won't fit in 24 GB | `g6e.xlarge` | 1× L40S 48 GB | 4 / 32 GB | Spot preferred (~$1.86/h on-demand) |

Both g6 sizes are the same L4 GPU, so TensorRT engines and benchmark numbers stay comparable across Phases 4, 6 and 7.

**GPU budget** *(Dec 2026 estimates from memory; revised for the Dec 30 plan; confirm on the AWS pricing page at W7-D4)*:

| Item | Est. hours / size | Est. cost |
|---|---|---|
| Phase 4 (W8–W9), g6.xlarge on-demand | ~20 h | ~$16 |
| Phase 6 (W12), g6.2xlarge on-demand | ~15 h | ~$15 |
| Phase 7 (W14–W15), mix of on-demand + spot | ~30–50 h | ~$15–40 |
| EBS gp3 volume, late Jan → Mar 20 | 200 GB × ~2 months | ~$32 |
| Data transfer out (results/videos only) | < 100 GB/month | ~$0 |
| **Total** | | **~$80–105** (budget cap: **$200**) |

The Hardware Track is separate from this one: its cap was **$600**, and the actual spend is **$765.58** (all parts bought, with shipping and tax).

**AWS guardrails:**
- **AWS Budgets** alerts at $50, $100, $150 and $200 (actual) plus a forecast alert at $200.
- **Auto-shutdown** on every instance: idle-stop script or `sudo shutdown -h +240` at boot for interactive blocks. Stop, don't just disconnect, at the end of every block.
- **Single persistent EBS volume** (gp3, 200 GB) for `/data`, checkpoints, engines and the Isaac Sim container cache. Stopped instances cost $0 compute, but the volume bills ~$16/month.
- **No Elastic IP** (billed when idle). Connect via the instance's public DNS or SSM Session Manager; update `~/.ssh/config` per launch.
- **Never download datasets back to the Mac.** Pull only results, plots and videos.
- **Root account** has MFA; daily work uses an IAM user/role, not root.

**Optional:** a Jetson Orin Nano / Orin NX turns W15's "training→edge" benchmark into a real edge device result. Decide by W14.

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
| W4 | Dec 30 | Planning (unscheduled) | | — | | | – | Roadmap reordered around perception, autonomy and simulation roles. Hardware Track added. First GPU use moved to Jan 25 |
| W4 | Dec 31 | AI Build | | BIAS-D1, BIAS-D2 | 6% | 18% | – | 15-state ESKF on branch `bias-estimation`. User wrote bias subtraction, F and Q blocks, and bias injection; agent did scaffolding, tests and review. F made exact (matches finite differences to 1e-8). MH_01: **1.85 cm** with and without ground-truth bias compensation (was 4.73 / 30.8 cm). 18/18 Debug + sanitizer tests, p99 ≤ 3.5 µs. Hardware budget updated to $765.58 |

---

## Datasets

| Phase | Dataset | Why | Size / note |
|---|---|---|---|
| 1, 5 | **EuRoC MAV** (Machine Hall 01–03) | 200 Hz IMU, stereo images and ground-truth 6-DoF poses; matches the 200 Hz design | ~1–2 GB per sequence, ASL CSV format |
| 2 | **KITTI** raw (synced+rectified) | LiDAR + camera + OXTS IMU, known extrinsics to perturb | Pick 2–3 drives (~5–20 GB) |
| 2 (alt) | **nuScenes mini** | 3D boxes for the GT exporter (W5) | ~4 GB. Avoid the full ~300 GB set |
| 3 | **KITTI tracking** | LiDAR, camera and object tracks with IDs, for scoring the tracker | Hold out a fixed set of sequences and never tune on them |
| 4/7 | COCO / KITTI object | Detection model export & INT8 calibration set | INT8 calibration needs ~500–1000 representative images |
| 6 | Self-generated (Isaac Lab) | Exact ground truth, varied lighting and noise | Stored on the cloud persistent volume |

Datasets live **outside** the repo (`~/datasets/` locally, `/data` on cloud) and are never committed. Check licenses: KITTI and nuScenes are non-commercial, which is fine for a portfolio but should be cited in READMEs. Check model licenses too: several well-known vision models ban commercial or military use.

**Media convention (all repos):** figures, GIFs and screenshots go in `docs/media/`, kept under ~10 MB each; longer videos are linked (e.g. GitHub release asset), not committed.

---

## Repo Topology *(✅ decided Dec 22)*

Most later phases consume `ekf_core`. Recommended: **separate repo per phase** (default names in *Deliverables at a Glance*), consuming `ekf_core` via CMake `FetchContent` pinned to a git tag (`v0.2.0` at end of Phase 1). This keeps each repo a clean portfolio piece, keeps `ekf_core` on C++17 while Phase 4 uses C++20, and makes the dependency explicit.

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

### Phase 1 follow-up · IMU bias estimation *(added Dec 30, target Sat Jan 23)*

**Repo:** `ekf-fusion-engine` · **Exit tag:** `v0.3.0` · **Needed by:** HW-D3 (Feb 6), because a real IMU has no ground-truth bias to subtract

**Why:** the filter has 9 states and no IMU bias. On EuRoC MH_01 it reaches 4.73 cm RMSE only because the replay subtracts the ground-truth initial bias; without that it is 30.8 cm. The simulated vision itself is about 3.5 cm in 3D (2 cm per axis), so the filter is currently worse than its own input.

**Time:** about two AI Build blocks. Thu Dec 31 is open because W4-D1 is done; use Thu Jan 7 next, in place of W5-D3 (already the first cut).

- **Deliverables:**
  - [x] **BIAS-D1** 15-state ESKF: gyro and accelerometer bias added as random walks; F and Q extended; bias corrected in `Predict()` and updated in `UpdateVision()`. *Where:* `include/ekf_core/`, `src/`
  - [x] **BIAS-D2** Tests: the state-transition matrix matches finite differences; a known constant bias is recovered on synthetic data; every existing test still passes. *Where:* `tests/test_state_estimator.cpp`
  - [ ] **BIAS-D3** EuRoC MH_01 table: 9-state vs 15-state, each with and without ground-truth bias compensation, plus the raw simulated vision error and new p50/p99 latency. *Where:* `README.md`, `TECHNICALDOCUMENT.md`
  - [ ] **BIAS-D4** Noise settings reviewed, with a short note on why the filter does or does not beat raw vision; ground-truth source corrected in the docs (Machine Hall used a Leica laser tracker, not Vicon); tag **`v0.3.0`**
- **Done when:** with `--no-bias-comp`, the 15-state filter beats the 9-state filter's 30.8 cm and has lower RMSE than the raw simulated vision; p99 < 50,000 ns. If it can't beat raw vision, BIAS-D4 explains why.
- **Not affected:** `lidar-camera-calib` stays pinned to `v0.2.0`. `fusion-tracker` doesn't need this either.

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
- **Warmup:** C++: `cpp-practice` · Python: `python-practice`
- **Both languages:** project 3D points through a pinhole camera, handling points behind it
- **Study:** camera model and distortion
- **Tasks: AI Build:** ground-truth exporter projecting 3D boxes onto images; outlier rejection, temporal sync & `.mcap` export *(alt plan, first cut if behind)*
- **Tasks: Weekend Sprint (Sat Jan 9):** Monte-Carlo convergence study; MCAP logs; phase write-up; confirm GPU quota
- **Deliverables:**
  - [ ] **W5-D1** GT exporter: 3D boxes → per-image 2D labels (JSON) + overlay images. *Where:* `lidar-camera-calib/apps/`, sample overlays in `docs/media/`
  - [ ] **W5-D2** Convergence study: ≥ 20 trials from ±5° / ±10 cm perturbations, with plot. *Where:* `docs/media/extrinsic_convergence.png`, `README.md`
  - [ ] **W5-D3** `.mcap` export of deskewed clouds + projections *(cut first if behind, or if Jan 7 goes to bias estimation)*. *Where:* `apps/`
  - [ ] **W5-D4** GPU quota cases checked; if denied or still open, follow up now while there is slack before W8. *Where:* Token Log "Notes" *(the smoke test moved to W7-D4)*
  - [ ] **Phase 2 exit:** deskew before/after GIF + convergence plot in README; tag **`v0.1.0`**
- **Done when:** median error < 1 cm and < 0.5° across ≥ 20 trials, documented; W5-D4 recorded. *(The 1 cm target is under review; see Open Decisions.)*

## Phase 3 — Camera + LiDAR Multi-Object Tracking

**Repo:** `fusion-tracker` · **Exit tag:** `v0.1.0` · **Compute:** Mac · **Buffer:** if behind, ship the LiDAR-only tracker and move W7-D1 to the Optional list.

**Why:** tracking was the largest gap between this roadmap and real perception postings, and it uses existing Kalman filter strength.

### W6 · Jan 11 – Jan 16
- **Warmup:** C++: `cpp-practice` · Python: `python-practice`
- **Both languages:** 2D box overlap (IoU) and non-maximum suppression
- **Study:** corners, optical flow and matching
- **Tasks: AI Build:** create the repo; KITTI tracking loader; `tracker_core` with a constant-velocity 3D filter per object; Mahalanobis gating; Hungarian assignment
- **Tasks: Weekend Sprint (Sat Jan 16):** track birth, confirmation and deletion; metrics script; run on pretrained 3D detections
- **Deliverables:**
  - [ ] **W6-D1** `tracker_core` (C++17, no file I/O, `Status` returns) with tests for prediction, gating and assignment. *Where:* `fusion-tracker/include/`, `src/`, `tests/`
  - [ ] **W6-D2** CLI that turns a KITTI sequence and a detection file into tracks. *Where:* `apps/`
  - [ ] **W6-D3** Baseline HOTA, MOTA and ID switches. *Where:* `README.md` → `## Results`
- **Done when:** one command reproduces W6-D3 on the held-out sequences; the detection source and its license are recorded.

### W7 · Jan 18 – Jan 23
- **Warmup:** C++: `cpp-practice` · Python: `python-practice`
- **Both languages:** nearest-neighbor matching with a distance limit
- **Study:** two-view geometry and PnP
- **Tasks: AI Build:** add camera detections to LiDAR tracks using the calibration; handle missed and late detections
- **Tasks: Weekend Sprint (Sat Jan 23):** failure study (occlusion, dropped sensor, wrong calibration); write-up; cloud smoke test
- **Deliverables:**
  - [ ] **W7-D1** Camera + LiDAR fusion, compared with LiDAR-only in one table. *Where:* `README.md` → `## Results`
  - [ ] **W7-D2** Failure study: results with a sensor dropped and with calibration off by a known amount. *Where:* `README.md` → `## Failure Modes`
  - [ ] **W7-D3** Tracking GIF with IDs. *Where:* `docs/media/tracking.gif`
  - [ ] **W7-D4** Cloud readiness: current g6 pricing confirmed, 15-min `g6.xlarge` smoke test (`nvidia-smi` + `docker run --gpus all`) passed and instance stopped. *Where:* Token Log "Notes"
  - [ ] **Phase 3 exit:** tag **`v0.1.0`**
- **Done when:** fusion and LiDAR-only are scored on the same held-out sequences, whether or not fusion wins; W7-D4 passed.

## Phase 4 — C++20 TensorRT GPU Perception

**Repo:** `trt-perception` · **Exit tag:** `v0.1.0` · **Compute:** `g6.xlarge`. Stop the instance at the end of every block. **Buffer:** if behind, INT8 moves to the Optional list and FP32/FP16 ship.

**Why two weeks:** few perception postings name TensorRT, but it is the bridge to GPU and AI inference roles. Put extra hours here first.

### W8 · Jan 25 – Jan 30
- **Warmup:** C++: `cpp-practice` · Python: `python-practice`
- **Both languages:** bilinear image resize
- **Study:** PyTorch tensors and automatic gradients
- **Tasks: AI Build:** `g6.xlarge` (Deep Learning Base GPU AMI, Ubuntu 22.04) + 200 GB gp3 at `/data` + Remote-SSH + idle auto-shutdown; CUDA 12 + TensorRT DevContainer (NGC `nvcr.io/nvidia/tensorrt`, `x86_64`); export a pretrained detector to ONNX
- **Tasks: Weekend Sprint (Sat Jan 30):** build FP32/FP16/INT8 engines (INT8 with a calibration set); baseline benchmark; start the C++ wrapper
- **Deliverables:**
  - [ ] **W8-D1** Cloud dev environment notes (launch, mount, connect, auto-shutdown) and GPU DevContainer. *Where:* `trt-perception/docs/cloud.md`, `.devcontainer/`, `docker/`
  - [ ] **W8-D2** One command builds FP32/FP16/INT8 engines from ONNX (e.g. `make engines`). *Where:* `scripts/`
  - [ ] **W8-D3** Baseline latency per precision, with GPU, driver and TensorRT versions. *Where:* `README.md` → `## Benchmarks`
- **Done when:** a fresh instance + the command in W8-D2 reproduces the engines; baseline numbers recorded.

### W9 · Feb 1 – Feb 6
- **Warmup:** C++: `cpp-practice` · Python: `python-practice`
- **Both languages:** ring buffer with timestamps
- **Study:** a small PyTorch training loop
- **Tasks: AI Build:** zero-copy C++20 TensorRT wrapper (CUDA streams, pinned memory); feed its detections to `tracker_core`
- **Tasks: Weekend Sprint (Sat Feb 6):** Nsight Systems trace of the steady-state loop; accuracy per precision; phase write-up
- **Deliverables:**
  - [ ] **W9-D1** C++20 inference wrapper library + tests. *Where:* `include/`, `src/`, `tests/`
  - [ ] **W9-D2** Nsight Systems trace summary showing no `cudaMalloc` after warmup. *Where:* `docs/media/nsys_steady_state.png`
  - [ ] **W9-D3** FP32 vs FP16 vs INT8 table: accuracy (mAP), p50/p99, GPU, TensorRT version. *Where:* `README.md` → `## Benchmarks`
  - [ ] **W9-D4** Detector and tracker running together on a KITTI sequence, with end-to-end latency. *Where:* `README.md`, GIF in `docs/media/`
  - [ ] **Phase 4 exit:** tag **`v0.1.0`**
- **Stretch:** CUDA-D1 and CUDA-D2 (one hand-written preprocessing kernel, see Optional)
- **Done when:** zero allocations in steady state; p99 < 15 ms on `g6.xlarge` (L4) for the FP16 engine; every number is reproducible from a documented command.

## Phase 5 — Visual-Inertial Localization with Factor Graphs

**Repo:** `graph-localization` · **Exit tag:** `v0.1.0` · **Compute:** Mac · **Buffer:** if behind, use the ESKF's existing pose input instead of the visual front end and move W10-D1 to the Optional list.

### W10 · Feb 8 – Feb 13
- **Warmup:** C++: `cpp-practice` · Python: `python-practice`
- **Both languages:** RANSAC line or plane fit
- **Study:** PyTorch datasets and data loaders
- **Tasks: AI Build:** visual front end on EuRoC with OpenCV: corners, Lucas–Kanade tracking, RANSAC, pose from known points
- **Tasks: Weekend Sprint (Sat Feb 13):** GTSAM factor graph with preintegrated IMU and visual measurements over a sliding window
- **Deliverables:**
  - [ ] **W10-D1** Visual front end with tests on a synthetic scene. *Where:* `graph-localization/src/`, `tests/`
  - [ ] **W10-D2** Factor-graph estimator CLI that replays a EuRoC sequence. *Where:* `apps/`
- **Done when:** the estimator completes one EuRoC sequence without diverging, and its trajectory error is recorded.

### W11 · Feb 15 – Feb 20
- **Warmup:** C++: `cpp-practice` · Python: `python-practice`
- **Both languages:** SE(3) pose interpolation
- **Study:** train a small image classifier
- **Tasks: AI Build:** run `ekf_core` and the factor graph on the same measurements; consistency check (NEES)
- **Tasks: Weekend Sprint (Sat Feb 20):** evaluation with `evo`; compute time; phase write-up
- **Deliverables:**
  - [ ] **W11-D1** Table: ESKF vs factor graph (ATE, RPE, NEES, time per update) on ≥ 3 sequences. *Where:* `README.md` → `## Results`
  - [ ] **W11-D2** Short note: when each approach is the better choice, and why. *Where:* `README.md`
  - [ ] **Phase 5 exit:** trajectory plot in README; tag **`v0.1.0`**
- **Done when:** both estimators use identical inputs and one command reproduces the table.

**Foundation check (Feb 20):** the tracker and localization repos each have a published accuracy number, and you can explain their code without help. If not, use the start of W12 to close that gap before moving on.

## Phase 6 — Simulation & MPC

**Repo:** `sim2real-eval` · **Exit tag:** `v0.1.0` · **Compute:** `g6.2xlarge` for W12 (Isaac Sim needs an RTX-class GPU and more than 16 GB of RAM; pull its ~20+ GB container to `/data` once), Mac for W13. **Buffer:** if Isaac Lab setup takes more than one block, switch to MuJoCo, which also runs on the Mac.

### W12 · Feb 22 – Feb 27
- **Warmup:** C++: `cpp-practice` · Python: `python-practice`
- **Both languages:** thread-safe sensor queue
- **Study:** detection losses and mAP
- **Tasks: AI Build:** headless stereo + IMU scene with moving objects and exact ground truth
- **Tasks: Weekend Sprint (Sat Feb 27):** run the localization and tracking code on simulated data at different lighting and noise levels
- **Deliverables:**
  - [ ] **W12-D1** Headless scene + launch script producing ≥ 3 sequences in the EuRoC-style format `ekf_cli` reads. *Where:* `sim2real-eval/sim/`, `scripts/`
  - [ ] **W12-D2** One-command report: ATE/RPE and tracking results at ≥ 2 lighting levels. *Where:* `scripts/evaluate.sh` → `docs/report.md`
- **Done when:** `ekf_cli` replays a generated sequence without modification, and W12-D2 regenerates the report end to end.

### W13 · Mar 1 – Mar 6
- **Warmup:** C++: `cpp-practice` · Python: `python-practice`
- **Both languages:** A* on a grid
- **Study:** transfer learning
- **Tasks: AI Build:** `mpc_core`: vehicle models and a constrained controller solved with OSQP. Same rules as `ekf_core`: no ROS or file I/O, `Status` returns, no `.inverse()`, no heap allocation per step after setup
- **Tasks: Weekend Sprint (Sat Mar 6):** double lane change; compare with MATLAB; phase write-up
- **Deliverables:** *(MPC-D1 – D4 from the former optional project)*
  - [ ] **W13-D1** Kinematic and dynamic bicycle models, with tests checking the analytic Jacobians against finite differences. *Where:* `sim2real-eval/mpc/`
  - [ ] **W13-D2** `mpc_core` controller returning a `Status` when no solution exists. *Where:* `sim2real-eval/mpc/`
  - [ ] **W13-D3** One reference problem solved in both C++ and MATLAB (`quadprog`), with the comparison saved. *Where:* `docs/`
  - [ ] **W13-D4** CLI that runs the double lane change, with plot and p50/p99 solve time. *Where:* `apps/`, `README.md` → `## Results`
  - [ ] **Phase 6 exit:** tag **`v0.1.0`**
- **Done when:** on the double lane change at 10 m/s, RMS lateral error < 0.20 m with zero limit violations; p99 solve time < 10 ms at a 20-step horizon *(starting targets; revise after the first baseline)*.

## Phase 7 — Deep Learning: Train and Deploy a Detector

**Repo:** `vision-training` · **Exit tag:** `v0.1.0` · **Compute:** `g6.xlarge` (on-demand interactive, spot overnight). **Python env:** pinned via `uv` or conda lockfile + NGC PyTorch container so training and TensorRT export share one CUDA version. **Buffer:** if behind, fine-tune only the last layers and still deploy.

### W14 · Mar 8 – Mar 13
- **Warmup:** C++: `cpp-practice` · Python: `python-practice`
- **Both languages:** Hungarian matching or a greedy version
- **Study:** attention and vision transformers
- **Tasks: AI Build:** reproducible training harness (DataLoader, AMP, seeding, W&B/TensorBoard, resume from checkpoint)
- **Tasks: Weekend Sprint (Sat Mar 13):** fine-tune a detector on KITTI object data; Jetson decision
- **Deliverables:**
  - [ ] **W14-D1** Training harness with config files and resume-from-checkpoint (spot-safe). *Where:* `vision-training/train/`
  - [ ] **W14-D2** Trained detector + held-out mAP, compared with the pretrained one. *Where:* `/data/checkpoints/`, metrics in `README.md`
- **Done when:** two runs with the same seed match within a stated tolerance; a spot interruption resumes cleanly.

### W15 · Mar 15 – Mar 20
- **Warmup:** C++: timed problems · Python: PyTorch shape-bug drills in `python-practice/my_problems/` (needs PyTorch installed)
- **Both languages:** redo the two weakest problems so far, timed
- **Tasks: AI Build:** export the trained detector through the Phase 4 wrapper into the Phase 3 tracker
- **Tasks: Weekend Sprint (Sat Mar 20):** end-to-end accuracy and latency; phase write-up; cloud teardown
- **Deliverables:**
  - [ ] **W15-D1** Export pipeline: checkpoint → ONNX → TensorRT engine → `trt-perception` wrapper. *Where:* `vision-training/export/`
  - [ ] **W15-D2** Table: PyTorch vs TensorRT FP16 (vs INT8) accuracy and p50/p99, plus tracking results with the new detector. *Where:* `README.md` → `## Benchmarks`
  - [ ] **W15-D3** Cloud teardown: needed artifacts copied off, instances terminated, EBS volume deleted, AWS bill trending to $0/day. *Where:* Token Log "Notes"
  - [ ] **Phase 7 exit:** tag **`v0.1.0`**
- **Done when:** accuracy drop PyTorch → TensorRT FP16 is quantified; AWS Cost Explorer shows no running resources.

## Launch

### W16 · Mar 22 – Mar 27 — Resume, Portfolio & Mock Loops
- **Warmup:** Full 45-min timed mock screens on your own (not with a company), alternating C++ geometry and Python/PyTorch tensor bugs
- **Tasks: AI Build:** polish all READMEs (deliverables already exist); overhaul resume keywords
- **Tasks: Weekend Sprint (Sat Mar 27):** finalize presentation; submit applications
- **Deliverables:**
  - [ ] **W16-D1** Each phase repo has: one-paragraph summary, hero GIF/figure, Benchmarks/Results table, build instructions, tagged release. *Where:* each repo's `README.md`
  - [ ] **W16-D2** Three resume versions (PDF): perception, autonomy and simulation, each leading with its strongest phases. *Where:* outside repos (personal docs)
  - [ ] **W16-D3** 15-min architecture deck covering the end-to-end pipeline (EKF → calibration → tracking → TensorRT → localization → simulation → training). *Where:* outside repos
  - [ ] **W16-D4** 10–15 applications submitted across the three roles, favoring high posted pay and remote or acceptable hybrid, tracked with date, company, role and link. *Where:* personal tracker
- **Done when:** all four W16 deliverables exist and at least one full mock loop is completed.

---

## Hardware Track — FlatSat with Event Camera

> **Separate from the schedule.** Runs Jan 4 – Mar 27 on extra hours only. It never uses a scheduled block, and a hardware delay never moves a W-numbered deliverable. **Agents:** don't count this toward a week's work unless the owner starts a hardware session.

**Repo:** `flatsat-event-cam` · **Exit tag:** `v0.1.0` · **Budget:** **$765.58** spent against a $600 cap, separate from AWS

**What it is:** two project ideas combined into one bench. A FlatSat is a flight system laid out on a desk. A Raspberry Pi 5 is the flight computer and runs `ekf_core` live on a real IMU. The Mac plays the simulated vehicle and sends it data over the network (hardware-in-the-loop). An event camera and one ordinary camera are then added as real vision sensors.

**Why:** it shows real sensor noise, timing jitter, calibration and dropouts, which data sets hide. An event camera reports only brightness changes at each pixel, so it handles fast motion and harsh light better than a normal camera.

```mermaid
flowchart LR
    MAC["Mac<br/>simulated vehicle"] -- "simulated IMU + pose" --> PI
    IMU["Real IMU"] --> PI["Raspberry Pi 5<br/>ekf_core live"]
    EVT["Event camera"] --> PI
    CAM["Visible or near-IR camera"] --> PI
    PI -- "estimate + timing" --> MAC
```

### Parts *(prices checked Dec 30, 2026)*

| Part | Price | Notes |
|---|---|---|
| Prophesee GenX320 kit for Raspberry Pi 5, part `PSKX320MPRPI5` ([TME](https://www.tme.eu/en/details/pskx320mprpi5/raspberry-pi-acessories/prophesee/)) | $421.39 | 320 × 320 pixels, 76° lens, no IR filter, Pi cable included. The US store may show a different price |
| TME US shipping | $14.90 | [Standard rate](https://www.tme.com/us/en-us/how-to-buy/7227/means-and-cost-of-transport/) up to 3 kg |
| [Raspberry Pi 5, 4 GB](https://www.pishop.us/product/raspberry-pi-5-4gb/) | $110.00 | Prophesee recommends 8 GB ([$175](https://www.pishop.us/product/raspberry-pi-5-8gb/)) |
| [Camera Module 3 NoIR](https://www.pishop.us/product/raspberry-pi-camera-module-3-noir/) + [Pi 5 camera cable](https://www.pishop.us/product/camera-cable-for-raspberry-pi-5/) | $31.45 | Sees visible and near-infrared light. **Not** a heat camera. The cable must be the 22-pin to 15-pin type |
| [ISM330DHCX IMU board](https://www.adafruit.com/product/4502) + [cable](https://www.adafruit.com/product/4397) | $20.90 | Gyroscope + accelerometer; plugs onto the Pi's pins without soldering |
| **Subtotal** | **$598.64** | List prices, before sales tax and PiShop/Adafruit shipping |
| **Actual total** | **$765.58** | All parts bought, with shipping and tax. $165.58 over the $600 cap |
| Already owned (assumed) | $0 | microSD card (16 GB+), 5 V USB-C power supply, network cable |

A USB webcam in place of the Camera Module saves $31.45. A thermal camera does not fit: a FLIR Lepton 3.5 board alone was listed at [$369.95](https://www.sparkfun.com/purethermal-mini-pro-jst-sr-with-flir-lepton-3-5.html).

### Compatibility *(checked Dec 30 from documents and source code, not on real hardware)*

- **OS:** use Prophesee's ready-made image, which is based on Raspberry Pi OS **Bookworm** with the driver and OpenEB already installed. The driver supports Linux kernels **up to 6.12**, not the 6.18 kernel in current Raspberry Pi OS (Trixie) ([Prophesee setup page](https://support.prophesee.ai/portal/en/kb/articles/starter-kit-rpi-5)). **Don't run a full system upgrade**, since a new kernel can break the driver.
- **Two cameras:** the Pi 5 has two camera ports. In the [event camera](https://github.com/prophesee-ai/rpi-sensor-drivers/blob/main/overlays/genx320-overlay.dts) and [Camera Module 3](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/arch/arm/boot/dts/overlays/imx708-overlay.dts) setup files, each port has its own data link, control bus, clock and power, so the two should not conflict. No published example of this exact pair was found.
- **Setup to try first:** `camera_auto_detect=0`, then `dtoverlay=imx708,cam0` and `dtoverlay=genx320,cam1`. Read the event camera through OpenEB and the other through Picamera2. If they conflict, swap ports, then fall back to a USB webcam.
- **Timing:** nothing found offers hardware sync between the two, so HW-D5 estimates the time offset in software.
- **Support:** Prophesee's kit page says active maintenance of OpenEB has concluded. Keep a copy of the image and source code.

### Milestones

| ID | Target | Deliverable | Done when |
|---|---|---|---|
| [ ] **HW-D1** | Jan 9 | Parts ordered by the owner; Prophesee image booted; both cameras seen by the Pi | Live events and live frames shown at the same time. If not, the webcam fallback is chosen |
| [ ] **HW-D2** | Jan 23 | Pi set up; C++ IMU driver with timestamps; noise measured from a long still recording (Allan variance) | 200 Hz with measured jitter; the noise numbers are used in `ekf_core` |
| [ ] **HW-D3** | Feb 6 | `ekf_core` running live on the Pi (needs BIAS-D1 – D4, `v0.3.0`) | p50/p99 latency on the Pi next to the Mac numbers |
| [ ] **HW-D4** | Feb 20 | Hardware-in-the-loop: the Mac simulates, the Pi estimates in real time | Error compared with the simulator's truth; delay, jitter and dropped-packet behavior recorded |
| [ ] **HW-D5** | Mar 6 | Event and frame cameras recording together, calibrated, with the time offset estimated | Reprojection error and time offset reported |
| [ ] **HW-D6** | Mar 20 | Same fast motion tracked by both cameras | Table of tracking error vs speed for each camera |
| [ ] **HW-D7** | Mar 27 | Camera measurements feeding `ekf_core`, short video, "what broke and how I fixed it" write-up; tag **`v0.1.0`** | README explains at least two real failures with data |

**If the event camera is late:** HW-D2 to HW-D4 don't need it, so keep going. **Cut first:** the live camera update in HW-D7, keeping the video and write-up.

---

## Optional After Launch (from Mar 29)

> Everything taken out of the original W6–W15 plan is kept here, along with extensions. Nothing here affects the Mar 27 deadline. Each item has a placeholder on the calendar: a free, all-day Monday entry from Mar 29 to Jun 21. **Agents:** don't start or schedule any of it unless the owner asks.

**Suggested order:** deep learning first, since that is the planned next focus, then CUDA kernels toward GPU / AI inference roles.

| # | Item | Moved from | Deliverable | Leads toward |
|---|---|---|---|---|
| [ ] 1 | Vision transformer (DINOv2 / Swin) for segmentation or depth | Old W13 | Fine-tuned model beats a frozen-backbone baseline on held-out data; attention maps for ≥ 3 scenes | Perception, AI |
| [ ] 2 | 3D detector (BEV / PointPillars) **or** vision-language model with LoRA | Old W14 | 3D AP or task metric on held-out data | Perception, AI |
| [ ] 3 | Auto-labeling with a foundation model | Old W14 | Precision and recall against the W5-D1 labels | Perception, AI |
| [ ] 4 | Hand-written CUDA kernels | Already optional | See the section below | GPU / AI inference |
| [ ] 5 | Multi-task backbone (ResNet / ConvNeXt) | Old W12 | Trained checkpoint and metrics | Perception, AI |
| [ ] 6 | Live 3D voxel map from detections or depth | Old W8 | Demo GIF from a replayed sequence | Perception, GPU |
| [ ] 7 | 3D Gaussian Splatting with `gsplat` | Old W11 | PSNR/SSIM on held-out views; fly-through video | Simulation, 3D vision |
| [ ] 8 | Larger simulation set with domain randomization | Old W9–W10 | ≥ 5 randomized sequences; closed loop with TensorRT perception | Simulation |
| [ ] 9 | MPC extensions (MPC-D5 – D7) | Already optional | MPC vs pure pursuit table; obstacle case; tracking with `ekf_core` estimates | Autonomy |
| [ ] 10 | FlatSat flight: Pixhawk, frame and optical flow sensor | New | HIL first, then a logged flight compared with simulation | Autonomy, hardware |
| [ ] 11 | Thermal camera on the FlatSat | New | Calibrated thermal + event recording | Perception, hardware |
| [ ] 12 | Remaining `cpp-practice` problems | Warmups | All 54 solved from memory | All |

---

## Optional After Launch — Hand-Written CUDA Kernels

> **Status:** after Mar 27, except that CUDA-D1 and CUDA-D2 are the W9 stretch item. **Agents:** don't start this unless the owner asks.

**Repo (default name):** `cuda-kernels` · **Exit tag:** `v0.1.0` · **Needs first:** W8–W9 (GPU dev environment and TensorRT wrapper) · **Compute:** `g6.xlarge`, roughly 10–15 h (~$8–12 on-demand) · **Size:** about 2 weeks at the normal cadence; week 1 stands alone

**Why:** 5 of the 11 best target reqs ask for CUDA / GPU programming, and it is the way into GPU and AI inference roles. Phase 4 runs models through TensorRT but never has the owner write a kernel.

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

---

## Open Decisions

| Decision | Needed by | Default if undecided |
|---|---|---|
| ~~Claude plan type~~ | ✅ Decided Dec 7 | **Pro**: `/usage` is the primary gauge |
| Upgrade to Max if sprints keep hitting the 5h cap | Any time | Stay on Pro; drop sprints to 2 agents |
| ~~Cloud provider & GPU type~~ | ✅ Decided Dec 7 | **AWS EC2 G6 (L4), us-east-1**: see Environments & Compute |
| ~~Cloud budget cap~~ | ✅ Decided Dec 7 | **$200 total** via AWS Budgets alerts |
| ~~Repo topology & names (W2-D6)~~ | ✅ Decided Dec 22 | **Separate repo per phase**, each consuming `ekf_core` via `FetchContent` pinned to a tag (`v0.2.0` first). Names: `lidar-camera-calib`, `trt-perception`, `sim2real-eval`, `vision-training` |
| ~~Order of phases after W5~~ | ✅ Decided Dec 30 | **Tracking → TensorRT → localization → simulation + MPC → deep learning**, ending Mar 27. Items taken out are in *Optional After Launch* |
| ~~Target roles~~ | ✅ Decided Dec 30 | **Perception, autonomy and simulation**, by pay and remote/hybrid. GPU / AI inference later |
| ~~Do the optional MPC project?~~ | ✅ Decided Dec 30 | **Yes, W13** (core part only) |
| ~~Weekly timed C++ problems?~~ | ✅ Decided Dec 30 | **Replaced** by `cpp-practice` (Mon/Wed/Fri), Python (Tue/Thu) and the weekly two-language problem |
| W5 calibration target: is < 1 cm realistic? | W5 Sprint (Jan 9) | Dec 30 result was 8.8 cm, and up/down and forward are barely measurable with this method. Revisit after W4-D2; if it can't be met, report rotation and sideways error against the target and state the limits for the other two directions |
| ~~Hardware parts order~~ | ✅ Closed Dec 31 | **Full list bought**, $765.58 with shipping and tax, over the $600 cap |
| Second FlatSat camera: visible or near-IR | Jan 9 | Near-IR (Camera Module 3 NoIR), which also sees visible light |
| New repo names | W6 | `fusion-tracker`, `graph-localization`, `flatsat-event-cam` |
| Detector for W6–W9 | W6 | A pretrained model with a permissive license (e.g. Apache 2.0) |
| Acceptable cities for hybrid roles | Mar 20 | Remote only |
| Jetson for edge benchmark | W14 Sprint | No (cloud-only numbers) |

---

> *(alt plan)* items come from a second, older 12-week calendar series that duplicates W1–W11 and treats W12 as Launch Week. The 16-week plan above is canonical. The Google Calendar was updated to match on Dec 30.
