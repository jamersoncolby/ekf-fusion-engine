# ekf-fusion-engine: Technical Document

**Version:** v0.2.0-pre (Phase 1, W3) · **Last updated:** Dec 21, 2026

This document describes the whole project: its goals, its architecture, every source file, the maths, every data interface, the build/CI/container toolchain, the reasons behind each design decision, measured results and known limitations.

How it relates to the other docs:
- [README.md](README.md) is the quick start.
- [ROADMAP.md](ROADMAP.md) is the schedule.
- [docs/phase1_guide.md](docs/phase1_guide.md) is the learning guide and checklist.

---

## Contents
1. [Objectives](#1-objectives)
2. [System overview](#2-system-overview)
3. [Repository layout](#3-repository-layout)
4. [Conventions: frames, time, units, naming](#4-conventions-frames-time-units-naming)
5. [Core library `ekf_core`](#5-core-library-ekf_core)
6. [Filter mathematics](#6-filter-mathematics)
7. [Replay application `ekf_cli`](#7-replay-application-ekf_cli)
8. [Data interfaces (end to end)](#8-data-interfaces-end-to-end)
9. [Build system (CMake)](#9-build-system-cmake)
10. [Containers and dev environment (Docker)](#10-containers-and-dev-environment-docker)
11. [Continuous integration](#11-continuous-integration)
12. [Testing strategy](#12-testing-strategy)
13. [Results](#13-results)
14. [Design decisions (with alternatives)](#14-design-decisions-with-alternatives)
15. [Known limitations and future work](#15-known-limitations-and-future-work)
16. [Lessons learned (debug log)](#16-lessons-learned-debug-log)
17. [Status and next steps](#17-status-and-next-steps)
18. [Glossary](#18-glossary)
19. [References](#19-references)

---

## 1. Objectives

### 1.1 Product goal
A **deterministic, framework-agnostic C++17 Error-State Extended Kalman Filter (ESKF)**. It fuses:
- **200 Hz IMU** samples (accelerometer + gyroscope), and
- **asynchronous visual pose updates** (camera-derived position, 10–30 Hz),

into a real-time estimate of position, velocity and orientation, each with an uncertainty (covariance).

### 1.2 Engineering goals (non-negotiable, from [AGENTS.md](AGENTS.md))
| Goal | How it's enforced |
|---|---|
| Real-time: p99 of one Predict+Update cycle < 50 µs | `MeetsRealTimeLatencyBudget` test (Release builds) |
| No heap allocation in `Predict()` / `UpdateVision()` | Fixed-size Eigen types only; no `std::vector`/`std::string` in the hot path |
| No exceptions in the hot path | Functions return a `Status` code |
| No explicit matrix inverse | Gain solved with `Eigen::LDLT` |
| Covariance stays healthy | Joseph-form update + symmetrize; tests check symmetry and positive-definiteness |
| Bad input never corrupts state | Guards run before any mutation; tests verify the state is unchanged after a rejection |
| Core is middleware-free | `ekf_core` depends only on Eigen; all I/O lives in `apps/` |
| Explicit frames in names | `p_world`, `q_world_body`, `R_world_body`, `a_world` |

### 1.3 Career/portfolio goals (from [ROADMAP.md](ROADMAP.md))
Phase 1 of a 16-week plan toward a robotics/perception role. The project has to show:
- modern C++ with numerical rigor;
- real sensor data (EuRoC) evaluated against ground truth;
- industry tooling: Docker, CMake packaging, CI with sanitizers, clang-tidy and Foxglove/MCAP.

`ekf_core` is also a **dependency for later phases**. Phase 2's LiDAR–camera calibration consumes it via CMake `FetchContent` at tag `v0.2.0`.

---

## 2. System overview

![System architecture](docs/media/system_architecture.png)

```mermaid
flowchart LR
  subgraph Inputs
    SYN[Synthetic generator]
    CSV[Legacy CSV log]
    EUR[EuRoC ASL CSVs<br/>imu0 + groundtruth]
  end
  subgraph apps["apps/ (ekf_cli, all I/O)"]
    LOAD["Loaders<br/>euroc.cpp / main.cpp"]
    SIM["Vision simulator<br/>GT + N(0,σ²)"]
    MERGE[Event merge<br/>stable_sort by t_ns]
    LOOP[Replay loop]
    EVAL[GT interpolation<br/>+ RMSE]
    OUTCSV[Trajectory CSV]
    OUTMCAP[MCAP writer<br/>foxglove.PoseInFrame]
  end
  subgraph core["ekf_core (pure maths, Eigen only)"]
    PRED[Predict]
    UPD[UpdateVision]
    ST[(x_, P_, q_world_body_)]
  end
  SYN --> MERGE
  CSV --> MERGE
  EUR --> LOAD --> MERGE
  LOAD --> SIM --> MERGE
  MERGE --> LOOP
  LOOP -- ImuMeasurement --> PRED
  LOOP -- VisionPoseMeasurement --> UPD
  PRED --> ST
  UPD --> ST
  ST -->|"state(), covariance()"| LOOP
  LOOP --> EVAL
  LOOP --> OUTCSV
  LOOP --> OUTMCAP
  OUTMCAP --> FOX[Foxglove]
```

**Three layers:**
1. **`ekf_core`:** a static library holding the filter. Its inputs are measurement structs and its outputs are a state, a covariance and a `Status`. It knows nothing about files, datasets or visualization.
2. **`ekf_cli`:** the application. It reads data, simulates missing sensors, orders events, drives the filter, evaluates the estimate against ground truth and writes CSV/MCAP.
3. **Tooling:** CMake, Docker, Dev Container, CI. These make the above reproducible on any machine.

---

## 3. Repository layout

| Path | Role | Owner |
|---|---|---|
| `include/ekf_core/state_estimator.hpp` | Public API: `Status`, measurement structs, `NoiseParams`, `StateEstimator` | user |
| `include/ekf_core/so3.hpp` | Rotation helpers `Skew()`, `ExpSO3()` (header-only, `inline`) | user |
| `src/state_estimator.cpp` | Filter maths: `Initialize`, `Predict`, `UpdateVision` | user |
| `apps/main.cpp` | `ekf_cli`: argument parsing, replay loop, evaluation, outputs | AI |
| `apps/euroc.hpp/.cpp` | EuRoC CSV loaders + simulated vision | AI |
| `apps/mcap_export.hpp/.cpp` | MCAP writer (optional, `EKF_ENABLE_MCAP`) | AI |
| `tests/test_state_estimator.cpp` | GoogleTest suite (`test_ekf`) | AI (rebuilt) |
| `CMakeLists.txt`, `cmake/ekf_coreConfig.cmake.in` | Build, options, install/export package | AI |
| `docker/Dockerfile`, `.dockerignore` | `dev` / `builder` / `runtime` images | AI (fixes) |
| `.devcontainer/devcontainer.json` | VS Code container config (`/workspace`, `/data` mounts) | AI (fixes) |
| `.github/workflows/ci.yml` | 5 CI jobs | AI |
| `.clang-format`, `.clang-tidy` | Style and static-analysis rules | AI |
| `scripts/fetch_euroc.sh` | Unpack a EuRoC sequence zip into `~/datasets/euroc/` | AI |
| `AGENTS.md`, `ROADMAP.md`, `docs/` | Rules, schedule, guides, diagrams | mixed |

The ownership split is deliberate. The filter maths (`src/`, `include/`) is written by hand for learning; plumbing is AI-assisted.

---

## 4. Conventions: frames, time, units, naming

### 4.1 Reference frames
| Name in code | Frame | Definition |
|---|---|---|
| `world` | World / navigation frame | Gravity-aligned, **z up**. For EuRoC, the ground-truth frame `R`. |
| `body` | Body frame | The **IMU frame** (EuRoC `S`). All IMU readings are expressed here. |

Naming pattern: `<quantity>_<frame>` for vectors, `<quantity>_<to>_<from>` for transforms.
- `p_world`, `v_world`, `a_world`: expressed in world.
- `a_body` / `linear_accel`, `w_body` / `angular_vel`: expressed in body.
- `R_world_body`, `q_world_body`: rotate a **body** vector into **world**. `v_world = R_world_body · v_body`.

EuRoC's IMU is mounted with **x pointing up** at rest: it reads ≈ +9.8 m/s² on x, not z. The filter handles this because it starts from the ground-truth orientation.

### 4.2 Quaternions
- **Hamilton** convention, Eigen's default. Composition `q_a * q_b` means "apply b, then a" in the active sense.
- The Eigen **constructor** order is `(w, x, y, z)`, but **memory/`.coeffs()`** order is `(x, y, z, w)`.
- EuRoC CSV order is `(w, x, y, z)`, which matches the constructor ([apps/euroc.cpp](apps/euroc.cpp)).
- open_vins and msckf_vio use the **JPL** convention instead. Beware when comparing code.

### 4.3 Time
| Where | Representation | Why |
|---|---|---|
| Datasets, MCAP, `ekf_cli` internals | `int64_t` nanoseconds since epoch (`t_ns`) | Exact; EuRoC native |
| Inside `ekf_core` | `double` seconds **relative to replay start** (`timestamp_sec`) | A `double` holding epoch seconds (~1.4·10⁹) resolves only ~0.24 µs. Relative time keeps ~1e-16 relative precision for `dt`. |

The CLI converts with `t_sec = (t_ns − t0_ns) · 1e-9`, where `t0_ns` is the first ground-truth timestamp.

### 4.4 Units
SI throughout: m, m/s, m/s², rad, rad/s, s. Gravity: `g_world = (0, 0, −9.81)`.

### 4.5 Naming and style
- Google-derived C++ style (`.clang-format`): 2-space indent, 100 columns.
- `PascalCase` functions, `snake_case_` private members, `kConstant` enumerators.

---

## 5. Core library `ekf_core`

### 5.1 Public API ([state_estimator.hpp](include/ekf_core/state_estimator.hpp))

```cpp
namespace ekf_core {
enum class Status { kOk = 0, kOutOfOrderTimestamp, kInvalidMeasurement, kNumericalInstability };

struct ImuMeasurement        { double timestamp_sec; Eigen::Vector3d linear_accel;  // body, m/s^2 (specific force)
                               Eigen::Vector3d angular_vel; };                      // body, rad/s
struct VisionPoseMeasurement { double timestamp_sec; Eigen::Vector3d position;      // world, m
                               Eigen::Matrix3d pos_covariance; };                   // m^2
struct NoiseParams           { double accel_sigma{0.02}; double gyro_sigma{0.02};
                               Eigen::Vector3d g_world{0, 0, -9.81}; };

class StateEstimator {
 public:
  static constexpr int kStateDim = 9;
  using StateVec = Eigen::Matrix<double, 9, 1>;
  using CovMat   = Eigen::Matrix<double, 9, 9>;
  void   Initialize(double timestamp_sec, const StateVec& initial_state, const CovMat& initial_cov);
  Status Predict(const ImuMeasurement& imu);
  Status UpdateVision(const VisionPoseMeasurement& vision);
  double          last_timestamp_sec() const;
  const StateVec& state() const;
  const CovMat&   covariance() const;
 private:
  bool initialized_; double last_timestamp_sec_;
  StateVec x_; CovMat P_; Eigen::Quaterniond q_world_body_; NoiseParams noise_;
};
}
```

### 5.2 State representation (the contract)
| `x_` index | Meaning | Frame/unit |
|---|---|---|
| 0–2 | position `p_world` | world, m |
| 3–5 | velocity `v_world` | world, m/s |
| 6–8 | orientation as a **rotation vector** (axis·angle) | rad; `q_world_body = ExpSO3(x[6..8])` |

The quaternion `q_world_body_` is the **authoritative** orientation. `x_[6..8]` is a copy, rewritten after every `Predict`/`UpdateVision` so that `state()` always means the same thing. `ekf_cli` relies on this to initialize from ground truth and to export orientation to MCAP.

**`P_` is the error-state covariance** over `[δp, δv, δθ]`: 9×9, with δθ a small rotation in the body frame. Section 6.1 explains why orientation uses an error state.

### 5.3 Status semantics
| Status | Returned by | Meaning | State changed? |
|---|---|---|---|
| `kOk` | both | Accepted and applied | yes |
| `kInvalidMeasurement` | both | A timestamp, vector or matrix contains NaN/Inf | **no** |
| `kOutOfOrderTimestamp` | `Predict`: `t ≤ last`; `UpdateVision`: `t < last` | Older than the filter's time | **no** |
| `kNumericalInstability` | `UpdateVision` | LDLT factorization of `S` failed | **no** |

### 5.4 Guard order and the "validate → check time → compute → commit" pattern
Each hot-path function is written as **guard clauses** (early `return`), then the maths, then the commit:
1. **Finite check first.** `!std::isfinite(t)` catches NaN and ±Inf. It must come before the time check because *every comparison with NaN is false*, so `NaN <= last` would silently pass.
2. **Time order.**
   - `Predict` rejects `t <= last`: `dt = 0` is meaningless and negative `dt` would integrate backwards.
   - `UpdateVision` rejects only `t < last`, because a camera frame may share an IMU timestamp. At 20 Hz vision on a 200 Hz IMU, *every* vision stamp coincides with an IMU stamp.
3. **Maths.**
4. **Commit `last_timestamp_sec_`.** Only `Predict` does this, for the reason below.

**Why `UpdateVision` doesn't advance time:** `last_timestamp_sec_` means *"the time the state has been propagated to"*. Suppose a vision update at 0.0125 s, between IMU samples at 0.010 and 0.015, moved the clock forward. The next `Predict` would then integrate only 2.5 ms instead of 5 ms, and the filter would silently lose time.

### 5.5 Rotation helpers ([so3.hpp](include/ekf_core/so3.hpp))
- `Skew(v)`: the 3×3 cross-product matrix `[v]×`, such that `Skew(a)·b = a × b`.
- `ExpSO3(θ)`: rotation vector to unit quaternion.
  - For `|θ| ≥ 1e-9`: `AngleAxisd(|θ|, θ/|θ|)`.
  - Below that, the first-order form `q ≈ (1, θ/2)`, normalized, which avoids dividing by ~0.
- Both are `inline` in a header. They are tiny and called in the hot path, and `inline` permits the definition in every translation unit (one-definition rule).

### 5.6 Memory and performance properties
- **No heap allocation in the hot path.** Every matrix is fixed-size (`Matrix<double,9,9>`, `Matrix<double,3,9>`, `Matrix<double,9,3>`, `Matrix3d`, `Vector3d`), so all of them live on the stack.
- **Aliasing safety.**
  - `P_ = F * P_ * F.transpose() + Q` is safe: Eigen evaluates matrix *products* into a temporary.
  - `F = F.transpose()` would **not** be safe; that's the classic aliasing bug.
- **No `auto` with Eigen expressions.** Every intermediate has an explicit type (e.g. `const Eigen::Vector3d a_world = ...`). `auto` would capture an unevaluated expression template.

---

## 6. Filter mathematics

### 6.1 Why an *error-state* filter
Orientation lives on a curved space: SO(3), the unit quaternions. It can't be added like a vector, and a quaternion has 4 numbers for 3 degrees of freedom, which makes a 4×4 covariance singular. The ESKF therefore splits the state:
- **Nominal state** (large, nonlinear): `p, v, q`, integrated directly from the IMU.
- **Error state** (small, approximately linear): `δx = [δp, δv, δθ] ∈ ℝ⁹`, with `δθ` a minimal 3-parameter rotation error, where `q_true = q ⊗ Exp(δθ)`.

The Kalman filter runs on the error state, whose small errors make linearization accurate. Corrections are *injected* back into the nominal state. Reference: Solà, *Quaternion kinematics for the error-state Kalman filter* (2017).

### 6.2 Process model (`Predict`)
Inputs: specific force `a_m` (body) and angular rate `ω_m` (body), with `dt = t − t_last`.

**Nominal propagation** (strapdown integration):
```
R      = R(q)                         (R_world_body)
a_w    = R · a_m + g_world            (gravity cancels the +9.81 the IMU reads at rest)
p     ← p + v·dt + ½·a_w·dt²          (uses the OLD v: update p before v)
v     ← v + a_w·dt
q     ← normalize( q ⊗ Exp(ω_m·dt) )  (right/local perturbation: body-frame rate)
```

**Error-state transition** `F` (9×9; blocks ordered δp, δv, δθ):
```
      ⎡ I   I·dt   0               ⎤
F  =  ⎢ 0   I     −R·[a_m]×·dt     ⎥
      ⎣ 0   0      I − [ω_m]×·dt   ⎦     (≈ Exp(ω_m·dt)ᵀ, first order)
```
- `F(p,v) = I·dt`: velocity error integrates into position error.
- `F(v,θ) = −R[a_m]×dt`: an attitude error mis-rotates the measured force, which creates a velocity error. At rest this is how **gravity couples attitude error into velocity**: a 1° tilt error leaks ~0.17 m/s² of gravity sideways.
- `F(θ,θ)`: how a body-frame attitude error evolves under rotation.

**Process noise** `Q` (block-diagonal):
```
Q = diag( 0₃,  σ_a²·dt²·I₃,  σ_g²·dt²·I₃ )
```
- `σ_a` and `σ_g` are treated as **per-sample** standard deviations of the accelerometer (m/s²) and gyro (rad/s) readings, so one sample adds `(σ·dt)²` of velocity or angle variance.
- Q must scale with `dt`; otherwise the filter's uncertainty would depend on the IMU rate.
- Off-diagonal Q blocks would also break symmetry.

**Covariance propagation:** `P ← F·P·Fᵀ + Q`.

### 6.3 Measurement model (`UpdateVision`)
The vision sensor measures position: `z = p + n`, `n ~ N(0, R_v)`, where `R_v = vision.pos_covariance`.
```
H  = [ I₃  0₃  0₃ ]                 (3×9)
y  = z − p̂                          (innovation / residual)
S  = H·P·Hᵀ + R_v                   (3×3 innovation covariance)
K  = P·Hᵀ·S⁻¹                       (9×3 gain), computed WITHOUT an inverse:
       S symmetric ⇒ Kᵀ = S⁻¹·(H·P)  ⇒  K = ldlt(S).solve(H·P)ᵀ
δx = K·y
inject:   p += δp,  v += δv,  q ← normalize(q ⊗ Exp(δθ)),  x[6..8] ← Log(q)
A  = I₉ − K·H
P ← A·P·Aᵀ + K·R_v·Kᵀ               (Joseph form)
P ← ½(P + Pᵀ)                       (symmetrize)
```
- **Why LDLT, not `.inverse()`:** solving is cheaper, more accurate, and reports failure through `ldlt.info()`. That becomes `kNumericalInstability`, checked *before* any mutation.
- **Why the Joseph form:** `(I−KH)P` is algebraically equal only for the optimal K, and in floating point it can lose symmetry and positive-definiteness. The Joseph form is a sum of PSD terms, so it stays PSD.
- **Why symmetrize anyway:** rounding still leaves ~1e-12 asymmetry after thousands of steps; without it the test's 1e-12 symmetry check fails.
- **How a position-only update fixes velocity and attitude:** through the **cross-covariance** in `P`. Predict builds correlations (`F(p,v)` links p and v, `F(v,θ)` links v and θ), so `K` distributes a position residual into all 9 error states. That's why the convergence test can start with zero velocity and still converge.

### 6.4 Observability note
With position-only updates, **roll and pitch** become observable through gravity, as long as there is enough motion and time. **Yaw** is observable only while the body **accelerates horizontally**; in hover or constant velocity it drifts. EuRoC MH_01 has enough motion.

---

## 7. Replay application `ekf_cli`

### 7.1 Command line ([apps/main.cpp](apps/main.cpp))
```
ekf_cli                                   1 s deterministic synthetic replay
ekf_cli <log.csv>                         legacy CSV ("IMU,t,ax,ay,az,wx,wy,wz" / "VIS,t,x,y,z")
ekf_cli --euroc <seq_dir | seq_dir/mav0>  EuRoC replay
  --out <file.csv>      (default estimated_trajectory.csv)
  --mcap <file.mcap>    (requires -DEKF_ENABLE_MCAP=ON)
  --vision-rate <hz>    (default 20)     --vision-sigma <m>  (default 0.02)
  --seed <n>            (default 42)     --no-bias-comp
```
`ParseArgs` validates everything up front: unknown flags, bad numbers, `--mcap` without MCAP support, and CSV and EuRoC given together.

### 7.2 Internal pipeline
1. **Load → `ReplayInput`** (`events`, `ground_truth`, `t0_ns`, `x0`, `P0`, `vision_pos_covariance`).
   - **Synthetic:** 200 IMU samples at 200 Hz reading (0, 0, 9.81) at rest-level, plus 10 Hz vision on a 1.5/−0.5 m/s line.
   - **CSV:** a legacy two-record-type file.
   - **EuRoC:** see 7.3.
2. **Event merge:** each record becomes a `LogRecord{type, timestamp_sec, timestamp_ns, v1, v2}`, ordered by `std::stable_sort` on `timestamp_ns`. *Stable* keeps IMU before vision at equal timestamps, so the filter **predicts to t before correcting at t**.
3. **Initialize** the estimator at relative time 0 with `x0`, `P0`.
4. **Replay loop:** IMU → `Predict`, vision → `UpdateVision`. Status counts are kept per enum value; rejected events are skipped (`continue`).
5. **Per accepted event:**
   - write a CSV row;
   - look up interpolated ground truth;
   - accumulate the squared position error (**after IMU steps only**, since vision steps were just pulled toward a noisy measurement);
   - optionally write MCAP messages.
6. **Summary:** event count, rejections by `Status`, and RMSE.

### 7.3 EuRoC specifics ([apps/euroc.hpp](apps/euroc.hpp))
- **Path:** accepts the sequence folder or its `mav0/`.
- **Window:** replays IMU samples only where ground truth exists (`gt.front().t_ns < t ≤ gt.back().t_ns`). Ground truth starts about 1 s after the IMU.
- **Initial state from the first ground-truth row:** `p`, `v`, and orientation as the rotation vector `angle·axis` of `q_world_body`.
  - Starting at zero with identity orientation would diverge immediately: the IMU's x-up mounting would look like a 9.8 m/s² sideways acceleration.
- **`P0 = 1e-4·I`:** about 1 cm, 1 cm/s and 0.01 rad (1σ).
- **Bias compensation (default on):** the filter has no bias states, so `ekf_cli` subtracts the **initial ground-truth biases** (`b_w`, `b_a` from the first ground-truth row) from every IMU sample. `--no-bias-comp` disables this.
- **Simulated vision** (`SimulateVisionFromGroundTruth`): EuRoC has no visual poses, so every `1/rate` s the ground-truth position gets added `N(0, σ²)` noise per axis.
  - `mt19937(seed)` makes it deterministic.
  - The first pose comes one period after the start.
  - The measurement covariance passed to the filter is `σ²·I`, so the filter is told the true noise level.
- **Ground-truth lookup for evaluation** (`GroundTruthAt`): linear interpolation of position and `slerp` of orientation between the bracketing ground-truth rows, with a monotone cursor (O(1) amortized, because queries arrive in time order).

### 7.4 Outputs
**Trajectory CSV** (`--out`):
```
timestamp_sec,p_world_x,p_world_y,p_world_z,v_world_x,v_world_y,v_world_z,pos_cov_trace,gt_p_world_x,gt_p_world_y,gt_p_world_z
```
- `pos_cov_trace` = trace of `P[0:3,0:3]`, in m², the total position variance.
- The ground-truth columns are empty when there's no ground truth (synthetic and CSV modes).

**MCAP** (`--mcap`), via [apps/mcap_export.cpp](apps/mcap_export.cpp):
| Topic | Content | Written |
|---|---|---|
| `/ekf/pose` | Estimate: `p_world`, `q_world_body = ExpSO3(x[6..8])` | every accepted event |
| `/groundtruth/pose` | Interpolated ground truth | when ground truth exists |
| `/vision/measurement` | The noisy measured position (identity orientation) | every vision event |

- Encoding: **JSON**, schema `foxglove.PoseInFrame` (JSON Schema embedded), `frame_id = "world"`.
- Message `logTime`/`publishTime` = absolute `t_ns`.
- Uncompressed: built with `MCAP_COMPRESSION_NO_ZSTD/NO_LZ4`, so no extra system libraries are needed.
- The writer uses the **pimpl** idiom (`struct Impl` behind `unique_ptr`), so the mcap headers are included by exactly one `.cpp`. That's also where `#define MCAP_IMPLEMENTATION` lives, because mcap is header-only and its implementation must be compiled exactly once.

---

## 8. Data interfaces (end to end)

### 8.1 EuRoC → `ekf_cli` structs
| EuRoC file (ASL) | Columns | Struct | Fields |
|---|---|---|---|
| `mav0/imu0/data.csv` | `t[ns], w_x,w_y,w_z [rad/s], a_x,a_y,a_z [m/s²]` (body S) | `EurocImuSample` | `t_ns, w_body, a_body` |
| `mav0/state_groundtruth_estimate0/data.csv` | `t[ns], p_xyz [m], q_wxyz, v_xyz [m/s], b_w_xyz [rad/s], b_a_xyz [m/s²]` (world R) | `EurocGroundTruth` | `t_ns, p_world, q_world_body, v_world, gyro_bias, accel_bias` |
| (generated) | — | `SimulatedVisionPose` | `t_ns, p_world` |

Parsing:
- `ParseRow<N>` (a template on the field count) uses `strtoll`/`strtod`, which is fast and doesn't allocate per field.
- It skips `#` header lines and malformed rows, and tolerates spaces after commas.
- Unused folders: `cam0/`, `cam1/` (images, for a later visual front-end) and `leica0/` (laser tracker).

### 8.2 `ekf_cli` → `ekf_core`
| From | To | Conversion |
|---|---|---|
| `EurocImuSample` | `ImuMeasurement` | `timestamp_sec = (t_ns − t0_ns)·1e-9`; `linear_accel = a_body − b_a0`; `angular_vel = w_body − b_w0` |
| `SimulatedVisionPose` | `VisionPoseMeasurement` | the same time conversion; `position = p_world`; `pos_covariance = σ²·I` |
| `EurocGroundTruth[0]` | `Initialize(0, x0, P0)` | `x0 = [p, v, angle·axis(q)]` |

### 8.3 `ekf_core` → outputs
`state()` (9-vector), `covariance()` (9×9) and the `Status` returns, mapped to the CSV/MCAP as in §7.4.

### 8.4 Dataset storage
- On the Mac: `~/datasets/euroc/<SEQ>/mav0/`, kept outside the repo and never committed.
- Inside the Dev Container: bind-mounted at **`/data`**, so the path is `/data/euroc/MH_01_easy`.
- Created by [scripts/fetch_euroc.sh](scripts/fetch_euroc.sh) from the ETH Research Collection archive:
  - `machine_hall.zip` (12 GB) contains `machine_hall/MH_01_easy/MH_01_easy.zip` (ASL format, 1.5 GB) and a `.bag` file (unused).
  - Extract only the inner zip, then run the script on it.

---

## 9. Build system (CMake)

### 9.1 Targets
| Target | Type | Sources | Links |
|---|---|---|---|
| `ekf_core` (alias `ekf_core::ekf_core`) | static library | `src/state_estimator.cpp` | `Eigen3::Eigen` (PUBLIC) |
| `ekf_cli` | executable (top-level only) | `apps/main.cpp`, `apps/euroc.cpp` (+ `apps/mcap_export.cpp` if MCAP) | `ekf_core`, `mcap_headers` |
| `test_ekf` | executable (top-level, `BUILD_TESTING`) | `tests/test_state_estimator.cpp` | `ekf_core`, `GTest::gtest_main` |
| `mcap_headers` | INTERFACE | — | include dir from FetchContent (SYSTEM), defines `NO_ZSTD/NO_LZ4` |

### 9.2 Options
| Option | Default | Effect |
|---|---|---|
| `ENABLE_SANITIZERS` | ON | ASan+UBSan in Debug, top-level only, in `$<BUILD_INTERFACE:>` so it never leaks to consumers |
| `BUILD_TESTING` | ON | Builds `test_ekf`, registers tests with `gtest_discover_tests` |
| `EKF_ENABLE_MCAP` | OFF | Fetches `foxglove/mcap` tag `releases/cpp/v2.2.0` and adds `--mcap` |
| `EKF_NATIVE_ARCH` | OFF | Adds `-march=native` **PUBLIC**ly (see §16, the crash this prevents) |

### 9.3 Compiler flags
- `ekf_core` PRIVATE: `-Wall -Wextra -Wpedantic -Werror`; Release `-O3`; Debug `-O0 -g`.
- `CMAKE_CXX_STANDARD 17`, extensions OFF.
- `CMAKE_EXPORT_COMPILE_COMMANDS ON` produces `build/compile_commands.json`, which clangd and clang-tidy read. It's generated; never edit it.

### 9.4 Top-level detection
`EKF_IS_TOP_LEVEL` is ON when this repo is the main project. When another repo pulls it in with `FetchContent`, only the **library** is defined: no CLI, no tests, no sanitizers, no install rules. A consumer therefore doesn't need GTest and doesn't inherit our sanitizer flags.

### 9.5 Packaging (for Phase 2)
`install(TARGETS/DIRECTORY/EXPORT)` plus a generated `ekf_coreConfig.cmake` (from [cmake/ekf_coreConfig.cmake.in](cmake/ekf_coreConfig.cmake.in), which re-finds Eigen with `find_dependency`) and `ekf_coreConfigVersion.cmake` (`SameMinorVersion`). Consumers use either:
```cmake
FetchContent_Declare(ekf_core GIT_REPOSITORY <repo> GIT_TAG v0.2.0)
FetchContent_MakeAvailable(ekf_core)
target_link_libraries(app PRIVATE ekf_core::ekf_core)
# or, after `cmake --install`:  find_package(ekf_core 0.2 REQUIRED)
```

### 9.6 Build directories in use
| Directory | Configure | Purpose |
|---|---|---|
| `build/` | Debug + sanitizers | Everyday development and `ctest` |
| `build-release/` | Release | Latency benchmark |
| `build-mcap/` | Release + `EKF_ENABLE_MCAP=ON`, no tests | EuRoC replay with MCAP |
| `build-tidy/` | Debug + MCAP, no tests | `clang-tidy -p build-tidy` (needs every `.cpp` in `compile_commands.json`) |

All are git-ignored (`build*/`). Re-run configure only when `CMakeLists.txt` or the options change; `cmake --build` rebuilds incrementally.

---

## 10. Containers and dev environment (Docker)

### 10.1 Dockerfile stages ([docker/Dockerfile](docker/Dockerfile))
| Stage | Base | Contents | Used by |
|---|---|---|---|
| `dev` | `ubuntu:22.04` | gcc 11, cmake, ninja, git, gdb, clang-format/-tidy, clangd, Eigen, GTest; user `devuser` (uid 1000); `/workspace` owned by devuser | Dev Container |
| `builder` | `dev` | `COPY` the source, Release build without tests | the runtime stage |
| `runtime` | `ubuntu:22.04` | `libstdc++6` + `/app/ekf_cli` only | deployment and the CI smoke test |

Fixes made on Dec 21:
- `builder` re-declares `ARG USERNAME`, because ARG values don't cross stages.
- `/workspace` is pre-created and chowned in `dev`, because `WORKDIR` creates it root-owned.
- `.dockerignore` keeps `.git`, `build*`, `docs` and data files out of the build context.

### 10.2 Dev Container ([.devcontainer/devcontainer.json](.devcontainer/devcontainer.json))
- Builds the `dev` target and runs as `devuser`.
- **Bind mounts:**
  - the repo → `/workspace` (edits are shared live with the Mac);
  - `~/datasets` → `/data`. `initializeCommand` creates it on the Mac first.
- Extensions: clangd, CMake Tools, the test adapter. `cmake.configureOnOpen: false`, so builds happen only when asked.
- **Mounts only apply when the container is created.** After changing `devcontainer.json`, run **Dev Containers: Rebuild Container**.
- To work in a separate window from the local one: **New Window → Dev Containers: Open Folder in Container…**

### 10.3 Host
- Apple Silicon Mac. Docker Desktop runs a Linux VM (14 CPUs, ~8 GB), and containers run as **arm64** Linux.
- CI runs on **x86_64**, which is relevant to the SIMD issue in §16.

---

## 11. Continuous integration

[.github/workflows/ci.yml](.github/workflows/ci.yml) runs on pushes to `main`, `v*` tags and pull requests.

| Job | Container | Does | Fails on |
|---|---|---|---|
| `build-and-test` | ubuntu:22.04 | Debug+ASan/UBSan build, `ctest` | Compile errors (`-Werror`), sanitizer reports, test failures |
| `lint` | ubuntu:22.04 | `clang-format --dry-run --Werror` on all sources; configure `build-tidy` (MCAP on); `clang-tidy` | Any format diff or tidy warning (`WarningsAsErrors: '*'`) |
| `benchmark` | ubuntu:22.04 | Release build, latency test, output to the job summary | Never (`continue-on-error`; shared runners are noisy) |
| `mcap-build` | ubuntu:22.04 | Release + MCAP build; synthetic replay to `.csv` + `.mcap` | Build failure or empty outputs |
| `docker-runtime-check` | host runner | Downloads the source tarball, `docker build --target runtime`, `docker run` | Image build or run failure |

**SHA-256 repository quirk.** This repo uses **SHA-256 object IDs**, 64-hex-character commit hashes, instead of SHA-1. `actions/checkout`'s git fetch can't resolve those, so it fails with "couldn't find remote ref".
- The container jobs work by accident: git isn't installed when checkout runs, so it falls back to the REST tarball.
- `docker-runtime-check` downloads the tarball explicitly with the job token.

---

## 12. Testing strategy

[tests/test_state_estimator.cpp](tests/test_state_estimator.cpp). Fixture: `x0 = 0`, `P0 = 0.5·I`, `Initialize(0, …)`.

| Test | Scenario | Checks |
|---|---|---|
| `ConvergesOnSyntheticConstantVelocityTrajectory` | 10 s, 200 Hz IMU with N(0, 0.02) noise, true v = (1.5, −0.5, 0), filter **starts at v = 0**; 10 Hz vision with σ = 5 cm | final position error < 0.15 m; position-covariance trace shrinks; P symmetric (< 1e-12) and positive-definite (LDLT `D > 0`) |
| `RejectsOutOfOrderTimestampsWithoutMutatingState` | a stale IMU sample, a duplicate IMU timestamp, stale vision | `kOutOfOrderTimestamp`; `x`, `P` bit-identical; `last_timestamp_sec` unchanged |
| `RejectsNonFiniteMeasurementsWithoutMutatingState` | NaN accel, Inf vision position | `kInvalidMeasurement`; no mutation |
| `MeetsRealTimeLatencyBudget` | 10,000 Predict+Update cycles, inputs built outside the timed region | prints p50/p95/p99; `p99 < 50,000 ns` **only when `NDEBUG`** (Release) |

Principles:
- **Deterministic seeds** (`mt19937(42)`), so CI is reproducible.
- **Property-style checks** (symmetry, PSD, no mutation) rather than hard-coded numbers.
- **Debug and Release have different jobs:** Debug + sanitizers *find bugs*; Release *measures speed*. Under sanitizers the latency loop still runs, as a memory-safety exercise.

Planned (Phase 1 remainder):
- a `kNumericalInstability` test (needs an `isPositive()` guard, §15);
- `Skew`/`ExpSO3` property tests;
- `PoseHistory` tests.

---

## 13. Results

### 13.1 Unit tests
4/4 pass in Debug+ASan/UBSan and in Release, locally (arm64) and in CI (x86_64).

### 13.2 Latency (Release, local)
| Host | Build | p50 | p95 | p99 |
|---|---|---|---|---|
| Apple Silicon Mac, Docker Linux VM (arm64), Ubuntu 22.04, gcc 11 | Release `-O3` (+`-march=native` at the time) | 958 ns | 1,250 ns | 1,292 ns |

About 39× under the 50 µs budget. **Re-measure** with the current default flags (`-O3`, no `-march=native`) before publishing the README row. For comparison, Debug+sanitizers measured p99 ≈ 132 µs, about 100× slower.

### 13.3 EuRoC MH_01_easy replay
| Configuration | Events | Rejected | Position RMSE |
|---|---|---|---|
| 20 Hz simulated vision, σ = 2 cm, **bias-compensated** | 40,019 (36,381 IMU + 3,638 vision) | 0 | **4.73 cm** |
| Same, **`--no-bias-comp`** | 40,019 | 0 | **30.8 cm** |

- The RMSE is evaluated after IMU steps only, against interpolated ground truth, over 184 s of flight.
- The 6.5× degradation without bias compensation is the motivation for bias states (§15).

---

## 14. Design decisions (with alternatives)

| # | Decision | Alternatives considered | Why this one |
|---|---|---|---|
| D1 | **ESKF** with a 9-D error state | Full-state EKF on quaternion (10-D); UKF | Minimal attitude parameterization; small-error linearization is accurate; industry standard for VIO (Solà, msckf_vio, open_vins) |
| D2 | Nominal orientation as a **quaternion**; `x[6..8]` as a rotation-vector mirror | Euler angles; rotation matrix | No gimbal lock; 4 numbers vs 9; cheap renormalization. The mirror keeps `state()` a plain 9-vector |
| D3 | **Right (local) perturbation** `q ⊗ Exp(δθ)` | Left/global | Matches body-frame gyro integration; simpler `F(θ,θ)` |
| D4 | **Status enum**, no exceptions | Exceptions; `std::optional`; error callbacks | Deterministic timing; no unwinding cost; forces the caller to decide (`[[nodiscard]]` can be added) |
| D5 | **Guards before mutation** with early returns | if/else-if chains; validate inside the maths | Strong exception-safety-like guarantee; independent, reorderable checks |
| D6 | **LDLT solve** for K | `.inverse()`; LLT; QR | Never form S⁻¹; LDLT handles semidefinite cases and reports failure; S is 3×3 so it's cheap |
| D7 | **Joseph form + symmetrize** | Simple `(I−KH)P` | Stays PSD under rounding; needed over 10⁴–10⁵ updates |
| D8 | **Fixed-size Eigen** everywhere | Dynamic `MatrixXd` | Stack allocation means zero heap in the hot path, and the compiler unrolls loops |
| D9 | **Relative `double` seconds** in core, `int64` ns in apps | ns everywhere; absolute seconds | Exact timestamps for I/O; precise `dt` in the maths; a simple core API |
| D10 | Vision **doesn't advance** filter time | Advance on any measurement | Prevents silently lost integration time (§5.4) |
| D11 | **Core/app split** (no I/O in `ekf_core`) | One executable | Reusable in ROS 2 or embedded code; testable; required by AGENTS.md |
| D12 | **Simulated vision** from ground truth | Run a real visual front-end now | Isolates filter correctness from vision errors; a real front-end comes later (see `study_src/VINS-Fusion`) |
| D13 | **Ground-truth bias compensation** flag | Add bias states now | Keeps Phase 1 at 9 states; makes the bias effect measurable (4.7 vs 30.8 cm) |
| D14 | **MCAP + JSON `foxglove.PoseInFrame`** | ROS bag; protobuf MCAP; CSV only | No ROS dependency; Foxglove understands it natively; JSON needs no codegen |
| D15 | MCAP **optional**, fetched by `FetchContent` | Vendored copy; always on | Default builds need no network; pinned tag; header-only |
| D16 | MCAP **without compression** | zstd/lz4 | No extra system libraries in the container or CI; files are small (MB) |
| D17 | **Pimpl** for the MCAP writer | Include mcap everywhere | One translation unit compiles mcap (`MCAP_IMPLEMENTATION`); faster builds; clean header |
| D18 | **Install/export** + top-level gating | Copy files between repos; git submodules | Phase 2 consumes `ekf_core::ekf_core` at a pinned tag, without our tests or sanitizers |
| D19 | `-march=native` **off by default**, PUBLIC when on | PRIVATE on the library only | Avoids the cross-object SIMD ABI crash; keeps binaries portable (Docker runtime, CI) |
| D20 | **Latency asserted only in Release** | Skip the test in Debug; looser Debug budget | Debug still exercises 10k cycles under sanitizers; the budget is meaningful only when optimized |
| D21 | **Multi-stage Docker** + Dev Container | Install the toolchain on macOS | Identical Linux toolchain locally and in CI; a slim runtime image |
| D22 | Datasets **outside the repo**, mounted at `/data` | Commit data; download in the container | GBs of data; one copy shared by every container and the future cloud layout (`/data` on AWS too) |

---

## 15. Known limitations and future work

| Limitation | Impact | Planned fix |
|---|---|---|
| **No IMU bias states** (9-state) | Real IMUs drift; the RMSE goes 4.7 → 30.8 cm without the ground-truth bias crutch | 15-state ESKF: add `δb_a`, `δb_g` (random walk), extend F and Q |
| **No ESKF reset Jacobian** after injection | Slight covariance inconsistency for large δθ | `P ← G·P·Gᵀ` with `G(θ,θ) = I − ½[δθ]×` |
| `ldlt.info()` doesn't catch an **indefinite S** | `kNumericalInstability` is practically unreachable; it can't be tested | Add `!ldlt.isPositive()` to the guard (W2-D1) |
| **Position-only** vision update | Yaw is weakly observable; the orientation part of a pose measurement is unused | Full 6-DoF pose update (`H` on δθ, rotation residual via `Log(q_meas ⊗ q̂⁻¹)`) |
| **No measurement delay handling** | A late camera frame (t < last IMU) is rejected | `PoseHistory` ring buffer + interpolation (W2-D2); later, state augmentation (MSCKF-style) |
| `initialized_` **is never checked** | Calling Predict before Initialize integrates from defaults | Return a status (e.g. `kNotInitialized`) or assert |
| **First-order** F and Q discretization | Small errors at low IMU rates or high rotation rates | Exact `Exp(−ω dt)`, closed-form Q, RK4/midpoint integration |
| `NoiseParams` **hard-coded** (no setter) | No tuning per IMU (EuRoC: accel ~2e-3 m/s²/√Hz, gyro ~1.7e-4 rad/s/√Hz) | Constructor/setter; noise densities in continuous units |
| No **outlier gating** | A bad vision fix is fully trusted | Mahalanobis χ² gate on `yᵀS⁻¹y` |
| Rotation vector near **π** | `AngleAxis` axis flips | Only affects the `x[6..8]` mirror; the quaternion stays authoritative |
| `ekf_cli` RMSE is **position only** | No orientation-accuracy number | Add attitude RMSE (`‖Log(q_gt⁻¹ q̂)‖`) and ATE/RPE (evo-style) |

---

## 16. Lessons learned (debug log)

| Symptom | Root cause | Fix / rule |
|---|---|---|
| Linker "undefined reference" | Declarations in the header, no definitions | Every declared function needs a definition in a `.cpp` |
| `-Werror` unused-parameter / missing-return errors on stubs | `-Wextra` + `-Werror` | `[[maybe_unused]]`, and return a value |
| `'bad'` failed to compile | Single quotes mean a `char` literal in C++ | Strings use `"double quotes"` |
| `~` vs `!` | `~` is bitwise NOT (`~true == -2`, which is truthy) | Logical NOT is `!` (MATLAB's `~`) |
| `(0, 0, -9.811)` became a scalar | The comma operator keeps the last value | `Eigen::Vector3d g{0.0, 0.0, -9.81}` |
| A struct holding itself | Infinite size / incomplete type | The member goes in the owning class |
| `F = F.transpose()` | Eigen aliasing | Never; use `transposeInPlace()` if needed |
| `isnan || isfinite` rejected good data | Inverted logic | `!std::isfinite(x)` covers NaN and ±Inf |
| Debug p99 ≈ 132 µs "failed" | `-O0` + sanitizers | Measure speed only in Release |
| Covariance asymmetry 1e-11 | Rounding over 2000 F·P·Fᵀ products | Symmetrize after each update |
| **CI mcap-build exit 139 (segfault) on x86 only** | `-march=native` applied PRIVATE to `ekf_core`, not to the app: the objects disagreed on Eigen's SIMD alignment. On ARM there is one vector width, so it couldn't happen locally. | Same SIMD flags on every target (PUBLIC); default off |
| CI checkout "couldn't find remote ref" (64-char hash) | Repo uses SHA-256 object format | Tarball download in the host job |
| clang-tidy couldn't find `mcap/writer.hpp` | That file wasn't in the non-MCAP `compile_commands.json` | Lint against an MCAP-enabled build (`build-tidy`) |
| EuRoC "0 rows" in the container | `/data` mount added after the container was created | **Rebuild Container** |
| Builder stage couldn't write `build/` | `WORKDIR` created `/workspace` as root | `mkdir` + `chown` in the `dev` stage |

---

## 17. Status and next steps

### 17.1 Done (as of Dec 21, 2026)
- **ESKF implemented by hand:** guards, Predict (strapdown + F/Q), UpdateVision (LDLT, Joseph, symmetrize). 4/4 tests pass.
- **CI:** all 5 jobs green on `main`.
- **EuRoC MH_01** replayed with 0 rejections at 4.73 cm RMSE; `mh01.mcap` written.
- **Packaging:** install/export, plus optional MCAP and Docker runtime image builds.
- **AWS (W1-D5):** project console with MFA, $200 budget with alerts, G/VT quota cases opened in **us-east-2** (on-demand 179788969600986, spot 179788955800416). Upgrade from the Free plan to Paid (and set a $200 spend limit) before the W5 GPU smoke test.
- **ROADMAP:** W1-D1, W1-D2, W1-D3, W1-D5 and W2-D3 ticked.

### 17.2 Remaining for Phase 1 (≈ 2.5–3.5 h)
1. **W2-D4:** open `mh01.mcap` in Foxglove (3D panel: `/ekf/pose` + `/groundtruth/pose`, display frame `world`, history size raised; optional Plot panel). Save the screenshot to `docs/media/foxglove_euroc.png`.
2. **W1-D4:** re-run `./build-release/test_ekf`, then put p50/p95/p99 and the EuRoC RMSE in the README Benchmarks table.
3. **W2-D1:** add `|| !ldlt.isPositive()` to the UpdateVision guard, plus a test that feeds a non-PD `pos_covariance` and expects `kNumericalInstability`.
4. **W2-D2:** `PoseHistory` ring buffer + `Query(t)` (lerp position, slerp orientation) + tests.
5. **W2-D6:** record the repo-topology decision in the ROADMAP Open Decisions table.
6. **W2-D5:** tag and push **`v0.2.0`**.
7. **Phase 1 exit check;** then the deep-study session (src, maths, Docker, CMake).

### 17.3 Housekeeping
- Commit today's documentation and ROADMAP updates.
- Keep `~/Downloads/machine_hall.zip` (it holds MH_02–05); delete `~/Downloads/euroc_tmp/`.

---

## 18. Glossary
| Term | Meaning |
|---|---|
| ESKF | Error-State Kalman Filter: KF on a small error state around a nonlinear nominal state |
| IMU | Inertial Measurement Unit: accelerometer (specific force) + gyroscope (angular rate) |
| Specific force | What an accelerometer measures: `a − g`. At rest it reads +g upward |
| Strapdown integration | Rotating body-frame IMU readings into the world frame and integrating |
| `[v]×` (Skew) | Matrix form of the cross product |
| Exp / Log (SO(3)) | Maps between a rotation vector (axis·angle) and a rotation |
| Innovation `y` / `S` | Measurement residual and its predicted covariance |
| Joseph form | PSD-preserving covariance update |
| LDLT | Symmetric factorization `S = L D Lᵀ` used to solve without inverting |
| PSD / PD | (Positive) semi-definite / definite: a valid covariance |
| RMSE | Root-mean-square error |
| ASan / UBSan | Address / UndefinedBehavior sanitizers: runtime bug detectors |
| MCAP | Open, indexed log container format for robotics (Foxglove) |
| Foxglove | Robotics visualization/debugging tool (3D, plots, timeline) |
| ASL format | EuRoC's CSV + image folder layout (`mav0/...`) |
| FetchContent | CMake mechanism to download and build a dependency at configure time |
| ODR | One Definition Rule; why `inline` header functions and one `MCAP_IMPLEMENTATION` matter |

## 19. References
- J. Solà, *Quaternion kinematics for the error-state Kalman filter*, arXiv:1711.02508 (2017).
- J. Solà, J. Deray, D. Atchuthan, *A micro Lie theory for state estimation in robotics*, arXiv:1812.01537 (2018).
- M. Burri et al., *The EuRoC micro aerial vehicle datasets*, IJRR 2016. Data: ETH Research Collection, DOI 10.3929/ethz-b-000690084.
- Eigen documentation: *Aliasing*, *Common pitfalls* (`auto`), *Alignment issues*.
- Foxglove: MCAP specification; `foxglove.PoseInFrame` schema.
- Study code (local, `../study_src/`): Sophus, manif, kalman, robot_localization, msckf_vio, open_vins, ethzasl_msf, FAST_LIO, VINS-Fusion, ORB_SLAM3, basalt.
