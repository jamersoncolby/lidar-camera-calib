# AGENTS.md

## Project Context
`lidar-camera-calib` is a C++17 library (`calib_core`) plus command-line tools for LiDAR motion deskewing and targetless camera–LiDAR extrinsic calibration on KITTI raw data. It consumes `ekf_core v0.2.0` (from the sibling repo `ekf-fusion-engine`) via CMake `FetchContent`, using a pinned tarball URL and SHA-256 hash.

The 16-week schedule lives in `../ekf-fusion-engine/ROADMAP.md` (Phase 2 is W3–W5). Check the current week's deliverables there before scoping work. The design and results write-up is [TECHNICALDOCUMENT.md](TECHNICALDOCUMENT.md).

## Working Agreement
- **No edits to `src/` or `include/`, and no builds, unless explicitly asked.** Explain the plan first and wait for a go-ahead. The user runs all builds and tests in the Dev Container.
- **Division of labour:** the agent handles plumbing (apps, loaders, CMake, CI, tests, docs); the user writes the core maths with guidance, unless they explicitly ask the agent to finish a function.
- **New module or repo:** give a big-picture overview (what / why / pipeline / finish line) before any code.
- **User background:** MATLAB/Simulink professional and rusty in C++. Explain in small steps, with MATLAB analogies where useful.
- **Git:** never `git add -A` or `git add .`. Stage files by name, and show the output before any commit. The user commits and pushes.
- **Secrets:** never read, stage or commit `github-recovery-codes.txt` or any credentials file.

## Build & Verification Commands
Run inside the Ubuntu 22.04 Dev Container (`docker/Dockerfile` target `dev`). The container has CMake 3.22, GCC 11.4 and clang-tidy 14. KITTI data is mounted at `/data` (host `~/datasets`).

- **Configure & Build (Debug + ASan/UBSan):**
  `cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DENABLE_SANITIZERS=ON && cmake --build build`
- **Run Unit Tests:**
  `ctest --test-dir build --output-on-failure`
- **Release build + deskew evaluation:**
  `cmake -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build-release`
  `./build-release/deskew_eval <drive_dir> <calib_dir> [first_scan=1] [num_scans=5] [voxel_m=0.5]`
- **Format (CI checks with `--dry-run --Werror`):**
  `clang-format -i include/calib_core/*.hpp src/*.cpp apps/*.hpp apps/*.cpp tests/*.cpp`
- **Static analysis (same as CI):**
  `cmake -B build-tidy -G Ninja -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=OFF && clang-tidy -p build-tidy --quiet src/*.cpp apps/*.cpp`
- **Local `ekf_core` checkout instead of the tarball:** add `-DFETCHCONTENT_SOURCE_DIR_EKF_CORE=../ekf-fusion-engine`

## Architecture Boundaries
- **Core library (`include/calib_core/`, `src/`):** pure maths on Eigen and `ekf_core`. No file I/O, KITTI parsing or visualization.
- **Apps (`apps/`):** KITTI loaders (`kitti.hpp/.cpp`), command-line tools and anything that touches files.
- **Tests (`tests/`):** GoogleTest, one file per core module (`test_deskew.cpp`, `test_plane_fit.cpp`, …).
- **New dependencies** (e.g. Sophus, GTSAM, OpenCV) must be added to both `docker/Dockerfile` and the CI `APT_PACKAGES` list. Agree on this with the user first.

## C++ & Numerical Invariants
- **Warnings:** `-Wall -Wextra -Wpedantic -Werror` must compile clean; clang-tidy must pass.
- **Error handling:** core functions return `ekf_core::Status` (`kOk`, `kInvalidMeasurement`, `kNumericalInstability`, …) and never throw.
- **Guard-then-write:** validate all inputs in a read-only pass before mutating outputs. Bad input must never corrupt state.
- **No explicit inversions:** never call `.inverse()` on matrices. Invert rigid transforms with `Rᵀ` and `−Rᵀt`; solve linear systems with `.ldlt()`, `.llt()` or `.colPivHouseholderQr()`.
- **Frames in names:** `T_camera_lidar`, `T_body_lidar`, `p_lidar`, `p_world`. `T_a_b` maps points from frame `b` to frame `a`.

## KITTI Facts (verified)
- Raw Velodyne scans are not motion-compensated. `timestamps.txt` is mid-sweep, and scans run back to back (~0.103 s each).
- The best-fitting timing model is clockwise with the seam behind the vehicle (`SweepConfig{π, clockwise=true}`), despite the readme's "counter-clockwise" wording. See TECHNICALDOCUMENT §6.3.
- `calib_imu_to_velo.txt` is `T_velo_imu` (= `T_lidar_body`): invert it to get `T_body_lidar`.
- `calib_velo_to_cam.txt` is `T_cam0_velo`. Camera projection also needs `R_rect_00` and `P_rect_xx` from `calib_cam_to_cam.txt`.
- Synced OXTS is 10 Hz. Poses follow the devkit's `convertOxtsToPose.m` (Mercator projection, first pose at the origin).

## Definition of Done
1. Builds cleanly under Debug sanitizers. `ctest` passes. clang-format and clang-tidy are clean.
2. New maths or guards get GoogleTest cases in the matching `tests/test_*.cpp`.
3. Results go in `README.md` → `## Results`, with detail in `TECHNICALDOCUMENT.md`. Tick the deliverable in `../ekf-fusion-engine/ROADMAP.md`.
