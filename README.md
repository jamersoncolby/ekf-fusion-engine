# C++17 Zero-Allocation EKF Sensor Fusion Engine

A deterministic, framework-agnostic C++17 Error-State Extended Kalman Filter (ESKF) fusing high-rate IMU measurements with asynchronous 6-DoF visual pose updates. Built with reproducible Docker DevContainers, Address/Undefined Behavior Sanitizers, and automated GitHub Actions CI.

## Architecture & Engineering Highlights
- **Decoupled Core Library (`ekf_core`):** Pure C++17 / Eigen3 math engine with zero dependencies on middleware or file I/O.
- **Numerical Stability:** Uses Cholesky (`LDLT`) solvers rather than explicit matrix inversion and enforces covariance symmetry on every update.
- **Defensive Real-Time Guards:** Rejects out-of-order timestamps, NaN/Inf sensor packets, and ill-conditioned updates without throwing exceptions.
- **Reproducible Tooling:** Multi-stage Ubuntu 22.04 Docker builds (`dev` vs. slim `runtime`) and automated `ASan`/`UBSan` verification on every push.

---

## Repository Structure & File Overview

```text
ekf-fusion-engine/
├── .devcontainer/
│   └── devcontainer.json
├── .github/workflows/
│   └── ci.yml
├── docker/
│   └── Dockerfile
├── include/ekf_core/
│   └── state_estimator.hpp
├── src/
│   └── state_estimator.cpp
├── apps/
│   └── main.cpp
├── tests/
│   └── test_state_estimator.cpp
├── .clang-format
├── .clang-tidy
├── .cursorrules
├── CMakeLists.txt
└── README.md
```

### 1. Core Estimation Library
* **`include/ekf_core/state_estimator.hpp`** — The public C++17 API contract defining the `StateEstimator` class, sensor measurement structs (`ImuMeasurement`, `VisionPoseMeasurement`), and non-throwing `Status` return codes. Kept strictly free of ROS, file I/O, or third-party middleware headers.
* **`src/state_estimator.cpp`** — Your core filter math implementation (`Initialize`, `Predict`, `UpdateVision`) using Eigen3 `.ldlt()` solvers and zero dynamic heap allocations in real-time callbacks.

### 2. Applications & Testing
* **`apps/main.cpp`** — A standalone CLI binary (`ekf_cli`) that runs deterministic log replay from CSV sensor records (or generates a synthetic trajectory) and outputs `estimated_trajectory.csv` with position, velocity, and covariance trace metrics.
* **`tests/test_state_estimator.cpp`** — A GoogleTest suite (`test_ekf`) verifying nominal trajectory convergence, covariance positive-definiteness via `LDLT`, out-of-order timestamp rejection, NaN/Inf guards, and real-time `p50`/`p95`/`p99` nanosecond latency budgets.

### 3. Build System & Containers
* **`CMakeLists.txt`** — Target-based CMake (`3.20+`) configuration separating the static `ekf_core` math library from the `ekf_cli` executable and `test_ekf` test runner. Enforces `-Wall -Wextra -Wpedantic -Werror` and toggles `ASan`/`UBSan` sanitizers in Debug builds.
* **`docker/Dockerfile`** — A three-stage Ubuntu 22.04 Dockerfile:
  * `dev`: Full development container with `clangd`, `clang-tidy`, `gdb`, Eigen3, and GoogleTest running as a non-root user (`devuser`).
  * `builder`: Compiles optimized Release binaries (`-O3 -march=native`).
  * `runtime`: Slim production deployment image containing only `libstdc++6` and the compiled `ekf_cli` binary.
* **`.devcontainer/devcontainer.json`** — Connects Cursor or VS Code directly inside the `dev` Docker stage with pre-configured `clangd` indexing and Ninja CMake integration.

### 4. CI/CD & Code Quality Standards
* **`.github/workflows/ci.yml`** — GitHub Actions pipeline that triggers on every push or pull request to `main`, compiling in Debug mode with memory sanitizers, running `ctest`, and verifying that the slim `runtime` Docker image builds cleanly.
* **`.clang-format`** — Enforces Google C++ formatting rules (2-space indentation, 100-column limit, left-aligned pointers) automatically on save.
* **`.clang-tidy`** — Static analyzer configuration catching bug-prone patterns, performance bottlenecks, and C++ Core Guidelines violations.
* **`.cursorrules`** — Project-level AI context instructing Cursor to adhere to C++17 RAII, zero-allocation hot paths, numerical stability best practices, and explicit coordinate frame naming.

---

## Real-Time Latency Benchmarks
Measured over 10,000 combined `Predict()` + `UpdateVision()` cycles (`-O3 -march=native`):
- **p50 Latency:** `<REPLACE_WITH_YOUR_P50>` ns
- **p95 Latency:** `<REPLACE_WITH_YOUR_P95>` ns
- **p99 Latency:** `<REPLACE_WITH_YOUR_P99>` ns

## Quick Start (Docker)
```bash
# 1. Build and run unit tests + latency benchmark
docker build -f docker/Dockerfile --target dev -t ekf-dev .
docker run --rm ekf-dev bash -c "cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build && ./build/test_ekf"

# 2. Build slim production runtime image and run deterministic replay
docker build -f docker/Dockerfile --target runtime -t ekf-runtime .
docker run --rm ekf-runtime
```

