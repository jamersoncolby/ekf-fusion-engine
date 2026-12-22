# Phase 1 Guide: Components, Functions & Bite-Sized Plan

Companion to [ROADMAP.md](../ROADMAP.md) Phase 1 (W1–W2). Written for someone coming from MATLAB/Simulink and re-learning C++.

> **Where we left off (Mon Dec 21, 2026):** the ESKF is written and passes 4/4 tests; CI is green (5 jobs); EuRoC MH_01 replays at 4.73 cm RMSE; AWS quotas are requested.
> **Next session**, in order:
> 1. ~~Foxglove screenshot (W2-D4).~~ Done Dec 22: `docs/media/foxglove_euroc.png`, shown in the README.
> 2. ~~README benchmark row (W1-D4).~~ Done Dec 22: p99 1,250 ns.
> 3. ~~`isPositive()` guard + instability test (W2-D1).~~ Done Dec 22: 5/5 tests.
> 4. ~~`PoseHistory` (W2-D2).~~ Done Dec 22: 11/11 tests.
> 5. ~~Topology decision (W2-D6).~~ Done Dec 22: separate repos + FetchContent.
> 6. ~~Tag `v0.2.0` (W2-D5).~~ Done Dec 22. **Phase 1 complete.**
> 7. Then the deep-study session.
>
> Full detail: [TECHNICALDOCUMENT.md §17](../TECHNICALDOCUMENT.md#17-status-and-next-steps).

Phase 1 = **one small C++ library (`ekf_core`)** + **one command-line app (`ekf_cli`)** that feeds it recorded data. Everything else (Docker, CMake, CI, tests) is plumbing around those two.

---

## Catch-Up Plan: Finish Phase 1 by Sat Dec 19

**Status on Mon Dec 14:** bites done so far = Docker Desktop installed, damaged `main.cpp`/tests rebuilt. No Phase 1 deliverable delivered yet; `src/state_estimator.cpp` is empty.

**Time available this week ≈ 10 h:** three 30-min evening slots, two 2-h Tue/Thu blocks, and one 4-h Saturday sprint.

**Who does what:**
- **You** = hand-written by you. Writing the filter maths yourself *is* no-AI practice, so it can use the warmup slots this week.
- **AI** = AI-assisted plumbing (CI, CMake, Docker fixes).

**If time runs short, protect in this order:**
1. W1-D1 (filter works)
2. W1-D2 (CI green)
3. W2-D2 (interpolation; Phase 2 needs it)
4. W2-D5 (`v0.2.0` tag)
5. Everything else

### Mon Dec 14 · 7:00–7:30 PM (30 min): Get into the container
- [x] Set `"cmake.configureOnOpen": false` in `.devcontainer/devcontainer.json` (so builds only happen when you say)
- [x] Command Palette → **Dev Containers: Reopen in Container**. First image build takes ~5–10 min
- [x] In the container's terminal: `g++ --version` and `cmake --version` print versions (proves the toolchain works)
- [x] Commit the current work (ROADMAP, guide, diagram, rebuilt `main.cpp` + tests)

### Tue Dec 15 · 6:00–8:00 PM (2 h): First build + `Predict()`
- [x] **You:** stub `src/state_estimator.cpp`: `Initialize` stores its inputs; `Predict`/`UpdateVision` just `return Status::kOk;`
- [x] First build: `cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DENABLE_SANITIZERS=ON && cmake --build build`
- [x] `ctest --test-dir build --output-on-failure` runs; the convergence test fails, *which is expected*. Practice reading the output
- [x] **You:** add `q_world_body_` (`Eigen::Quaterniond`) and a `NoiseParams` struct to the header
- [x] **You:** write `Skew()` and `ExpSO3()`
- [x] **You:** write `Predict()` (nominal propagation, then `F`, `Q`, `P = F P Fᵀ + Q`)

### Wed Dec 16 · 7:00–7:30 PM (30 min): Guards
- [x] **You:** `IsValid()` (NaN/Inf) and `CheckTimestamp()` (Predict rejects `t <= last`; UpdateVision rejects `t < last`)
- [x] Tests 2 and 3 pass

### Thu Dec 17 · 6:00–8:00 PM (2 h): `UpdateVision()` → W1-D1, W1-D2
- [x] **You:** `UpdateVision()`: `S`, LDLT check → `kNumericalInstability`, `K`, inject, Joseph form, symmetrize
- [x] All 4 tests pass under Debug + ASan/UBSan → **W1-D1** ✔
- [x] Push to GitHub; CI goes green → **W1-D2** ✔ (**AI** helps if CI disagrees with your container)

### Fri Dec 18 · 7:00–7:30 PM (30 min): Benchmark → W1-D4
- [x] Release build (`build-release`), run `./build-release/test_ekf`, copy the printed p50/p99
- [x] Add a `## Benchmarks` table to `README.md` (host = M4 Pro in `dev` container, build = Release, data = synthetic) → **W1-D4** ✔

### Sat Dec 19 · 4:00–8:00 PM (4 h): W2 deliverables (AI-assisted sprint)
- [x] **AI:** one test for `kNumericalInstability` → **W2-D1** ✔
- [x] **You + AI review:** `PoseHistory` ring buffer + `Query(t)` (lerp + slerp) + tests → **W2-D2** ✔
- [x] **AI:** CI fails on clang-format / clang-tidy errors → **W2-D3** ✔
- [x] **AI:** fix Dockerfile `builder` stage (`ARG USERNAME`) + add `.dockerignore`; `docker build --target runtime` succeeds
- [x] **AI:** CMake `install()`/`export()` so other repos can `FetchContent` `ekf_core` → push tag **`v0.2.0`** → **W2-D5** ✔
- [x] **You:** record the repo-topology decision in ROADMAP *Open Decisions* (5 min) → **W2-D6** ✔
- [x] **You (non-AI, 15 min):** AWS account, MFA, Budgets alerts, GPU quota requests → **W1-D5** ✔ (approval takes days; it's needed by Jan 9)

### Moved to the Phase 2 buffer (W3, Dec 21–26) unless Saturday finishes early
- [x] **W1-D3** EuRoC replay in `ekf_cli`: download one sequence (~1–2 GB), `LoadEurocImu`, `LoadEurocGroundTruth`, `SimulateVisionFromGroundTruth`, trajectory CSV
- [x] **W2-D4** `--mcap` export + Foxglove screenshot
- [x] **Phase 1 exit** README extras (Foxglove screenshot); needs W2-D4

Per the ROADMAP rule, if these slip, note them under W3 rather than silently carrying them.

---

## Mental Model (MATLAB → C++)

| C++ piece | What you already know |
|---|---|
| `StateEstimator` class | A **MATLAB System object**: private properties hold state; `Initialize()` ≈ `setupImpl`, `Predict()` ≈ `stepImpl` |
| `Predict()` at 200 Hz | Integrator subsystem running at the IMU rate |
| `UpdateVision()` at ~10 Hz | **Triggered subsystem** fired when a camera pose arrives |
| `Status` enum | An error/valid output port, instead of throwing an error |
| `ekf_cli` | The test-harness script that loads a log and calls `step` in a loop |
| GoogleTest file | `matlab.unittest` test class |
| Docker Dev Container | A pinned "toolbox install": same compiler & libraries on every machine and in CI |
| CMake | The build recipe (like a project file); Ninja runs it |

---

## Component 1: `ekf_core` (the filter library)

**Files:** `include/ekf_core/state_estimator.hpp` (exists), `src/state_estimator.cpp` (you write it, W1-D1).

**Rule:** pure maths only, so no file I/O, no printing, no exceptions, no heap allocation in `Predict`/`UpdateVision`.

### Data types (in the header)
`Status`, `ImuMeasurement`, `VisionPoseMeasurement`.

### What the header is missing
An error-state filter keeps:
- a **nominal state**: `p_world`, `v_world`, and orientation as a quaternion → add `Eigen::Quaterniond q_world_body_`
- an **error-state covariance** `P_` (9×9) over δp, δv, δθ

**State-vector contract (`ekf_cli` depends on this):** `StateVec` slots `[6..8]` hold the orientation as a **rotation vector** (axis × angle, the log of `q_world_body`).
- `Initialize()` must set `q_world_body_ = ExpSO3(initial_state.segment<3>(6))`.
- After every `Predict()`/`UpdateVision()`, write the current orientation back into `x_.segment<3>(6)` (e.g. `Eigen::AngleAxisd aa(q_world_body_); x_.segment<3>(6) = aa.angle() * aa.axis();`), so `state()` always means the same thing.
- MATLAB analogy: `rotvec` ↔ `quat` conversion, like `rotvec(quaternion(...))`.

Also add a small `NoiseParams` struct (accel noise σ, gyro noise σ, gravity). IMU bias states (15-D error state) are a later upgrade, not W1.

### Public functions

| Function | Job |
|---|---|
| `Initialize(t0, x0, P0)` | Set starting state & covariance; mark initialized |
| `Predict(imu)` → `Status` | Propagate state and `P_` forward by `dt` using one IMU sample |
| `UpdateVision(vision)` → `Status` | Correct state with a camera position via Kalman gain |
| `state()`, `covariance()`, `last_timestamp_sec()` | Read-only accessors (exist) |

### Private helpers (suggested names)

| Helper | Job |
|---|---|
| `Skew(v)` | 3×3 cross-product matrix [v]× |
| `ExpSO3(rotvec)` | Rotation vector → quaternion (gyro integration, applying δθ) |
| `IsValid(imu)` / `IsValid(vision)` | `.allFinite()` checks → `kInvalidMeasurement` |
| `CheckTimestamp(t, allow_equal)` | `Predict`: reject `t <= last` · `UpdateVision`: reject `t < last` (a camera frame may share an IMU timestamp) → `kOutOfOrderTimestamp` |
| `BuildTransition(a_body, w_body, dt)` | 9×9 Jacobian `F` |
| `BuildProcessNoise(dt)` | 9×9 `Q` |
| `InjectErrorState(dx)` | `p += δp`, `v += δv`, `q = q * ExpSO3(δθ)`, normalize |
| `Symmetrize()` | `P_ = 0.5 * (P_ + P_.transpose())` |

**Guards run before any state changes.** The tests check that a rejected measurement leaves the state bit-for-bit untouched.

### `Predict` maths (no biases; `g_world = (0, 0, -9.81)`)

```
dt       = imu.t - last_t
R        = q.toRotationMatrix()
a_world  = R * a_body + g_world          // stationary IMU reads +9.81 up → a_world = 0
p_world += v_world*dt + 0.5*a_world*dt^2
v_world += a_world*dt
q        = (q * ExpSO3(w_body*dt)).normalized()

F = I9 + dt * [ 0  I   0          ]
              [ 0  0  -R*Skew(a)  ]
              [ 0  0  -Skew(w)    ]
Q = diag(0, σa²·dt²·I, σg²·dt²·I)
P = F*P*F' + Q
```

### `UpdateVision` maths (position measurement, `H = [I3 0 0]`)

```
y  = z - p_world                       // innovation
S  = H*P*H' + R_meas                   // 3x3
K  = P*H' / S   →   K = (S.ldlt().solve(H*P)).transpose()     // no .inverse() allowed
if S.ldlt().info() != Eigen::Success → return kNumericalInstability
dx = K*y   → InjectErrorState(dx)
P  = (I-K*H)*P*(I-K*H)' + K*R_meas*K'  // Joseph form: keeps P positive-definite
Symmetrize()
```

---

## Component 2: `ekf_cli` (replay app)

**File:** `apps/main.cpp`. All file I/O lives here, never in `ekf_core`.

| Function | Job | Deliverable |
|---|---|---|
| `LoadEurocImu(path)` | Read `mav0/imu0/data.csv` (timestamp ns, gyro xyz, accel xyz) | W1-D3 |
| `LoadEurocGroundTruth(path)` | Read `mav0/state_groundtruth_estimate0/data.csv` (p, q, v) | W1-D3 |
| `SimulateVisionFromGroundTruth(gt, rate_hz, sigma)` | **EuRoC has no visual poses**, so synthesize them from ground truth + noise at ~10 Hz | W1-D3 |
| `MergeByTimestamp(imu, vision)` | One time-ordered event list | W1-D3 |
| `RunReplay(events, estimator)` | IMU → `Predict`, vision → `UpdateVision`; count rejected statuses | W1-D3 |
| `WriteTrajectoryCsv(path)` | Estimated trajectory alongside ground truth | W1-D3 |
| `WriteMcap(path)` | Export for Foxglove | W2-D4 |

> **Status (Dec 21):** These are already written as plumbing in `apps/euroc.hpp/.cpp`, `apps/mcap_export.hpp/.cpp` and `apps/main.cpp` (merge, replay, CSV, MCAP, RMSE). Read them to study the code; you don't need to write them.
> Usage: `./build/ekf_cli --euroc /data/euroc/MH_01_easy [--mcap out.mcap]`.

Initialize the filter from the **first ground-truth pose**. Starting level and at rest makes it diverge immediately.

---

## Component 3: `PoseHistory` (W2-D2, pose interpolation)

New code in `ekf_core`. Phase 2's LiDAR deskewing asks "where was the body at time t?"

| Name | Job |
|---|---|
| `StampedPose` | Struct: `t`, `p_world`, `q_world_body` |
| `PoseHistory` | Fixed-capacity **ring buffer**; no allocation after construction |
| `Push(pose)` | Add newest, overwrite oldest when full |
| `Query(t)` → `std::optional<StampedPose>` | Bracket `t`; lerp position, `slerp` orientation; empty if out of range |

The W1/W2 warmups (ring buffer, interpolation queue, `std::optional`) are practice for exactly this.

---

## Component 4: Tests & Benchmark

`tests/test_state_estimator.cpp`:

| # | Test | Checks |
|---|---|---|
| 1 | `ConvergesOnSyntheticConstantVelocityTrajectory` | Position error < 0.15 m after 10 s; covariance shrinks |
| 2 | `RejectsOutOfOrderTimestampsWithoutMutatingState` | `kOutOfOrderTimestamp`; state & `P` unchanged |
| 3 | `RejectsNonFiniteMeasurementsWithoutMutatingState` | `kInvalidMeasurement`; state & `P` unchanged |
| 4 | `MeetsRealTimeLatencyBudget` | p99 Predict+Update < 50,000 ns |
| W2 | One test for `kNumericalInstability` | Completes W2-D1 |

Test 4's printed p50/p99 (Release build) is the README benchmark row (W1-D4).

---

## Component 5: Infrastructure

| Piece | Status | Next |
|---|---|---|
| `docker/Dockerfile` (dev / builder / runtime stages) | Exists | Build it locally (bite 2) |
| `.devcontainer/devcontainer.json` | Exists | "Reopen in Container" (bite 2) |
| `CMakeLists.txt` | Exists | Builds once `src/` has code (bite 3) |
| `.github/workflows/ci.yml` | Exists | Add format/tidy enforcement (W2-D3) |
| `install()`/`export()` + `v0.2.0` tag | Missing | W2-D5 |

---

## MATLAB → Eigen Cheat Sheet

| MATLAB | Eigen (C++) |
|---|---|
| `zeros(3,1)`, `eye(9)` | `Eigen::Vector3d::Zero()`, `CovMat::Identity()` |
| `x(4:6)` *(1-based)* | `x.segment<3>(3)` *(0-based!)* |
| `P(1:3,1:3)` | `P.block<3,3>(0,0)` |
| `A'` | `A.transpose()` |
| `A\b` | `A.ldlt().solve(b)` |
| `P*H'/S` | `(S.ldlt().solve(H*P)).transpose()` |
| `any(~isfinite(x))` | `!x.allFinite()` |
| `quatmultiply(q1,q2)` | `q1 * q2` (`Eigen::Quaterniond`) |
| `norm(v)` | `v.norm()` |
| `trace(A)` | `A.trace()` |

Most common slip: **indexing starts at 0**.

## C++ Refresher Notes (things this codebase uses)

| Syntax | Meaning |
|---|---|
| `const T& x` | Pass by reference, read-only (no copy). Default for anything bigger than a `double` |
| `[[nodiscard]]` | Compiler warns if the caller ignores the return value |
| `enum class Status` | Scoped enum, written `Status::kOk` |
| `namespace ekf_core { … }` | Like a package prefix |
| `static constexpr int kStateDim = 9;` | Compile-time constant |
| `using CovMat = Eigen::Matrix<double, 9, 9>;` | Type alias (fixed-size, lives on the stack, no heap) |
| `std::optional<T>` | "A `T` or nothing", like returning `[]` in MATLAB but type-safe |
| `.hpp` / `.cpp` | Declarations (what exists) / definitions (how it works) |
