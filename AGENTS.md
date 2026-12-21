# AGENTS.md

## Project Context
`ekf-fusion-engine` is a deterministic, framework-agnostic C++17 Error-State Extended Kalman Filter (ESKF) library (`ekf_core`) fusing 200 Hz IMU measurements with asynchronous 6-DoF visual pose updates.

The 16-week development schedule lives in [ROADMAP.md](ROADMAP.md). Check the current week's deliverables there before scoping work.

## Build & Verification Commands
Always run builds and tests inside the Ubuntu 22.04 DevContainer (`docker/Dockerfile` target `dev`).

- **Configure & Build (Debug + ASan/UBSan):**
  `cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DENABLE_SANITIZERS=ON && cmake --build build`
- **Run Unit Tests:**
  `ctest --test-dir build --output-on-failure`
- **Run Release Latency Benchmark:**
  `cmake -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build-release && ./build-release/test_ekf`
- **Format C++ Files:**
  `clang-format -i include/ekf_core/*.hpp src/*.cpp apps/*.hpp apps/*.cpp tests/*.cpp`
- **Static Analysis (same check as CI):**
  `cmake -B build-tidy -G Ninja -DEKF_ENABLE_MCAP=ON -DBUILD_TESTING=OFF && clang-tidy -p build-tidy src/*.cpp apps/*.cpp`

## Architecture Boundaries
- **Pure Math Core (`include/ekf_core/`, `src/`):** Keep `ekf_core` strictly free of ROS 2, file I/O, or visualization dependencies. All middleware and log-parsing logic belongs in `apps/`.
- **Error Handling:** Never throw exceptions inside `Predict()` or `UpdateVision()`. Return `ekf_core::Status` enums (`kOk`, `kOutOfOrderTimestamp`, `kInvalidMeasurement`, `kNumericalInstability`).

## Non-Negotiable C++ & Numerical Invariants
- **Zero-Allocation Hot Paths:** Never allocate heap memory (`new`, `std::vector::push_back` without `reserve`, `std::string`) inside `Predict()` or `UpdateVision()`.
- **No Explicit Matrix Inversions:** Never call `.inverse()` on Eigen matrices. Solve linear systems using `.ldlt()`, `.llt()`, or `.colPivHouseholderQr()`.
- **Covariance Health:** Symmetrize `P_` after every measurement update (`P_ = 0.5 * (P_ + P_.transpose())`) and reject non-finite (`NaN`/`Inf`) or out-of-order timestamps before mutating state.
- **Coordinate Frames:** Encode reference frames explicitly in variable names (e.g., `T_world_body`, `p_world`, `v_world`).

## Definition of Done
Before finishing any task:
1. Ensure code compiles cleanly with `-Wall -Wextra -Wpedantic -Werror`.
2. Add or update GoogleTest cases in `tests/test_state_estimator.cpp` for any new math or edge-case guards.
3. Verify `ctest` passes under Debug sanitizers and Release `p99` cycle latency remains under 50,000 ns.

