# C++17 Zero-Allocation EKF Sensor Fusion Engine

A deterministic, framework-agnostic C++17 Error-State Extended Kalman Filter (ESKF) fusing high-rate IMU measurements with asynchronous 6-DoF visual pose updates. Built with reproducible Docker DevContainers, Address/Undefined Behavior Sanitizers, and automated GitHub Actions CI.

![System architecture](docs/media/system_architecture.png)

## Architecture & Engineering Highlights
- **Decoupled Core Library (`ekf_core`):** Pure C++17 / Eigen3 math engine with zero dependencies on middleware or file I/O.
- **Numerical Stability:** Uses Cholesky (`LDLT`) solvers rather than explicit matrix inversion and enforces covariance symmetry on every update.
- **Defensive Real-Time Guards:** Rejects out-of-order timestamps, NaN/Inf sensor packets, and ill-conditioned updates without throwing exceptions.
- **Real-Data Replay:** Replays EuRoC MAV sequences against ground truth and exports MCAP for Foxglove Studio.
- **Reproducible Tooling:** Multi-stage Ubuntu 22.04 Docker builds (`dev` vs. slim `runtime`), `ASan`/`UBSan`, `clang-format`, and `clang-tidy` on every push.
- **Consumable Package:** Installs and exports `ekf_core::ekf_core` for `find_package` or `FetchContent` consumers.

---

## Repository Structure

```text
ekf-fusion-engine/
├── .devcontainer/devcontainer.json   # VS Code Dev Container (dev stage, ~/datasets mounted at /data)
├── .github/workflows/ci.yml          # build+test (sanitizers), lint, benchmark, MCAP build, runtime image
├── docker/Dockerfile                 # dev / builder / runtime stages
├── cmake/ekf_coreConfig.cmake.in     # package config for find_package(ekf_core)
├── include/ekf_core/
│   ├── state_estimator.hpp           # public API: StateEstimator, measurements, Status codes
│   ├── so3.hpp                       # rotation helpers: Skew(), ExpSO3()
│   └── pose_history.hpp              # StampedPose + PoseHistory ring buffer
├── src/state_estimator.cpp           # filter math: Initialize, Predict, UpdateVision
├── src/pose_history.cpp              # Push() + Query(t): lerp position, slerp orientation
├── apps/
│   ├── main.cpp                      # ekf_cli: synthetic / CSV / EuRoC replay
│   ├── euroc.hpp, euroc.cpp          # EuRoC ASL CSV loaders + simulated vision poses
│   └── mcap_export.hpp, .cpp         # optional MCAP writer (-DEKF_ENABLE_MCAP=ON)
├── tests/test_state_estimator.cpp    # GoogleTest suite + latency benchmark (test_ekf)
├── scripts/fetch_euroc.sh            # unpack a downloaded EuRoC zip into ~/datasets/euroc
├── docs/                             # phase guides, architecture diagram
├── .clang-format, .clang-tidy
├── AGENTS.md                         # rules for AI coding agents working in this repo
├── TECHNICALDOCUMENT.md              # full design, maths, interfaces, decisions, results
├── ROADMAP.md                        # 16-week development schedule
└── CMakeLists.txt
```

### Core library (`ekf_core`)
- **`state_estimator.hpp`**: the API. It defines `StateEstimator`, `ImuMeasurement`, `VisionPoseMeasurement` and the non-throwing `Status` return codes (`kOk`, `kOutOfOrderTimestamp`, `kInvalidMeasurement`, `kNumericalInstability`).
- **State vector (9):** `[p_world (3), v_world (3), rotation vector (3)]`, with `q_world_body = ExpSO3(x.segment<3>(6))`.
- **`state_estimator.cpp`**:
  - Predict: `P = F P Fᵀ + Q`.
  - Update: `K` solved with `.ldlt()`, then a Joseph-form covariance update and a symmetrize step.
  - `Predict()` and `UpdateVision()` do no heap allocation.
- **`pose_history.hpp`**: `PoseHistory`, a fixed 512-pose ring buffer (about 2.5 s at 200 Hz, no heap use).
  - `Push(pose)` rejects non-finite or non-increasing timestamps.
  - `Query(t)` returns the pose at time `t`: linear interpolation of position and `slerp` of orientation between the two bracketing poses. It returns `std::nullopt` outside the stored range and never extrapolates.

### Replay app (`ekf_cli`)
- Merges IMU and vision events in time order and feeds them to the filter.
- Writes `estimated_trajectory.csv` with the estimate, the position covariance trace, and ground truth when it is available.
- Prints rejection counts per `Status` and, for EuRoC, the position RMSE.

---

## Quick Start

### Option A: VS Code Dev Container (day-to-day development)
1. Install Docker Desktop and the VS Code **Dev Containers** extension.
2. Open this folder in VS Code and run **Dev Containers: Reopen in Container**. After changing `.devcontainer/` or `docker/`, run **Rebuild Container** instead.
3. In the container terminal (`/workspace` is this repo; `/data` is `~/datasets` on the host):

```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DENABLE_SANITIZERS=ON
cmake --build build
ctest --test-dir build --output-on-failure
./build/ekf_cli                        # 1 s synthetic replay -> estimated_trajectory.csv
```

### Option B: plain Docker (no VS Code)
```bash
docker build -f docker/Dockerfile --target dev -t ekf-dev .
docker run --rm -it -v "$PWD":/workspace -v "$HOME/datasets":/data ekf-dev \
  bash -c "cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build && ./build/test_ekf"

# Slim runtime image: compiles inside the builder stage, ships only the binary
docker build -f docker/Dockerfile --target runtime -t ekf-runtime .
docker run --rm ekf-runtime
```

> The `dev` image holds only the toolchain. The source comes from the `-v "$PWD":/workspace` mount.

---

## EuRoC Replay

1. Download a sequence in ASL format (e.g. `MH_01_easy.zip`) from the [EuRoC MAV dataset page](https://projects.asl.ethz.ch/datasets/euroc-mav/).
2. Unpack it on the host:
   ```bash
   scripts/fetch_euroc.sh ~/Downloads/MH_01_easy.zip     # -> ~/datasets/euroc/MH_01_easy/mav0
   ```
3. Replay it inside the container:
   ```bash
   ./build/ekf_cli --euroc /data/euroc/MH_01_easy --out mh01.csv
   ```

The vision updates are **simulated** from ground truth, by default at 20 Hz with σ = 2 cm (`--vision-rate`, `--vision-sigma`, `--seed`). That lets the filter be checked against ground truth before a real visual front-end exists.

The filter has no IMU-bias states yet. By default the replay subtracts the ground-truth initial biases; use `--no-bias-comp` to see the raw drift.

## Foxglove Visualization (MCAP)

```bash
cmake -B build-mcap -G Ninja -DCMAKE_BUILD_TYPE=Release -DEKF_ENABLE_MCAP=ON
cmake --build build-mcap
./build-mcap/ekf_cli --euroc /data/euroc/MH_01_easy --mcap mh01.mcap
```

Open `mh01.mcap` in [Foxglove](https://foxglove.dev) and add a 3D panel. It holds three `foxglove.PoseInFrame` topics, all in frame `world`:
- `/ekf/pose`
- `/groundtruth/pose`
- `/vision/measurement`

![Foxglove: EKF estimate vs. ground truth on EuRoC MH_01](docs/media/foxglove_euroc.png)

*EuRoC MH_01_easy in Foxglove. The plots show x and y position over the full 182 s run. The thick orange line is Vicon ground truth and the thin blue line is the ESKF estimate (IMU at 200 Hz + simulated 20 Hz vision poses, σ = 2 cm). Position RMSE is 4.73 cm.*

The MCAP headers are fetched at configure time, so the first configure needs network access.

---

## Real-Time Latency Benchmarks

The benchmark runs 10,000 combined `Predict()` + `UpdateVision()` cycles in a Release build (`-O3`; add `-DEKF_NATIVE_ARCH=ON` for `-march=native`). The CI job publishes informational numbers; the table below records local runs.

| Host | Build | Data | p50 (ns) | p95 (ns) | p99 (ns) |
|------|-------|------|---------:|---------:|---------:|
| Apple M4 Pro, Dev Container (Ubuntu 22.04 arm64), Dec 22 2026 | Release `-O3` | synthetic, 10k cycles | 959 | 1,042 | 1,250 |

```bash
cmake -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build-release
./build-release/test_ekf --gtest_filter='*Latency*'
```

---

## Using `ekf_core` from Another CMake Project

```cmake
include(FetchContent)
FetchContent_Declare(ekf_core
  GIT_REPOSITORY https://github.com/<you>/ekf-fusion-engine.git
  GIT_TAG        v0.2.0)
FetchContent_MakeAvailable(ekf_core)   # only the library is built (no CLI/tests)

target_link_libraries(my_node PRIVATE ekf_core::ekf_core)
```

Alternatively, run `cmake --install build --prefix <dir>` and then use `find_package(ekf_core 0.2 REQUIRED)`.

---

## Code Quality

```bash
clang-format -i include/ekf_core/*.hpp src/*.cpp apps/*.hpp apps/*.cpp tests/*.cpp
cmake -B build-tidy -G Ninja -DEKF_ENABLE_MCAP=ON -DBUILD_TESTING=OFF && clang-tidy -p build-tidy src/*.cpp apps/*.cpp
```

CI fails on any formatting difference or `clang-tidy` warning.

## Acknowledgements

The EuRoC MAV dataset is described in: M. Burri, J. Nikolic, P. Gohl, T. Schneider, J. Rehder, S. Omari, M. Achtelik and R. Siegwart, "The EuRoC micro aerial vehicle datasets," *International Journal of Robotics Research*, 2016.
