# lidar-camera-calib: Technical Document

**Version:** pre-v0.1.0 (Phase 2, W3 in progress) · **Last updated:** Dec 27, 2026

This document explains the whole project: the problem it solves, the pipeline from raw KITTI data to a calibrated LiDAR–camera pair, the coordinate frames, the deskew maths, how results are validated, the toolchain, and the current status.

How it relates to the other docs:
- [README.md](README.md) is the quick start.
- The schedule lives in the `ekf-fusion-engine` [ROADMAP.md](https://github.com/jamersoncolby/ekf-fusion-engine/blob/main/ROADMAP.md) (Phase 2, W3–W5).
- The pose interpolation this repo depends on is documented in the `ekf-fusion-engine` [TECHNICALDOCUMENT.md](https://github.com/jamersoncolby/ekf-fusion-engine/blob/main/TECHNICALDOCUMENT.md) (§5.7).

---

## Contents
1. [The problem](#1-the-problem)
2. [Pipeline: the big picture](#2-pipeline-the-big-picture)
3. [Sensors and data (KITTI raw)](#3-sensors-and-data-kitti-raw)
4. [Coordinate frames and naming](#4-coordinate-frames-and-naming)
5. [Motion distortion and deskew](#5-motion-distortion-and-deskew)
6. [Validation](#6-validation)
7. [Reuse of Phase 1 (`ekf_core`)](#7-reuse-of-phase-1-ekf_core)
8. [Repository layout](#8-repository-layout)
9. [Build, container and CI](#9-build-container-and-ci)
10. [Status, open questions and next steps](#10-status-open-questions-and-next-steps)
11. [Glossary](#11-glossary)
12. [References](#12-references)

---

## 1. The problem

A self-driving car carries a **LiDAR** (accurate 3D points, no colour) and **cameras** (rich colour and texture, no depth). Perception systems fuse them, e.g. "this pixel belongs to a car, and that car is 23 m away". Fusing them requires knowing **exactly where the LiDAR sits relative to each camera**: a 3D rotation plus a translation, called the **extrinsic calibration** `T_camera_lidar`.

Small errors matter. A 1° rotation error moves a point 30 m away by about 30 m × tan(1°) ≈ **52 cm** in the scene, enough to paint a pedestrian's pixels onto the background.

This repo builds, in C++17, a **targetless** extrinsic calibration pipeline: it estimates `T_camera_lidar` from ordinary driving data, with no checkerboard. KITTI publishes the true extrinsic, so the result can be scored in degrees and centimetres.

*MATLAB analogy:* the Lidar Toolbox `lidarCameraCalibrator` app, minus the checkerboard. This repo is the engine underneath something like that.

### Objectives (Phase 2, W3–W5)

| # | Objective | Measured by |
|---|---|---|
| O1 | Remove motion distortion from LiDAR scans | Plane-fit RMS residual lower after deskew than before, on ≥ 2 KITTI drives (W3) |
| O2 | Estimate `T_camera_lidar` from a perturbed start | Rotation (°) and translation (cm) error vs KITTI's published extrinsic (W4) |
| O3 | Use the calibration to produce training labels | 3D boxes projected to per-image 2D labels + overlays (W5) |
| O4 | Engineering quality carried over from Phase 1 | `-Werror`, ASan/UBSan tests, clang-format/clang-tidy in CI, `Status` returns, no throws in maths |

---

## 2. Pipeline: the big picture

![Pipeline](docs/media/diagrams/01_pipeline.svg)

*Figure 1. Data flows top to bottom: KITTI inputs → W3 makes scans trustworthy → W4 estimates the transform → W5 uses it. `ekf_core`'s `PoseHistory` (Phase 1) supplies the car's pose at any time.*

| Week | Stage | What it does | Why it is needed | Deliverable |
|---|---|---|---|---|
| W3 | **Per-point time** | Labels each point with the instant it was measured, from its azimuth | KITTI gives only scan start/end times | D2-1 ✅ |
| W3 | **Deskew** | Moves every point into the sensor frame at one reference time `t_ref` | The car moves ~1.5 m during one sweep; an unmoved scan is smeared | D2-3 |
| W3 | **Plane-fit residual** | Fits a plane to a flat patch and reports RMS distance, before vs after | Proves deskew works on real data | W3-D3 |
| W4 | **RANSAC + temporal offset** | Rejects outlier correspondences; estimates any LiDAR–camera clock offset | One bad match or a few ms of offset can bias the optimizer | W4-D2 |
| W4 | **Extrinsic optimizer** | Searches SE(3) for the `T_camera_lidar` that best aligns LiDAR edges with image edges | The core of calibration | W4-D1 |
| W4 | **Comparison** | Error vs KITTI's published `calib_velo_to_cam` | Objective score | W4-D3 |
| W5 | **GT label exporter** | Projects 3D boxes into images → 2D labels (JSON) + overlays | Feeds Phase 3's detector | W5-D1 |

**Why deskew comes first.** The W4 optimizer aligns LiDAR geometry with image edges. A smeared scan aligns badly with *every* candidate transform, so the optimizer converges to the wrong answer. Clean input is a prerequisite for a correct calibration.

---

## 3. Sensors and data (KITTI raw)

**Dataset:** KITTI raw, *synced + rectified* drives from 2011-09-26, stored outside the repo at `~/datasets/kitti` on the host and mounted at **`/data/kitti`** in the Dev Container. Currently downloaded: drives **0001** and **0005** (154 frames), plus calibration files.

| Sensor | Rate | Data | Notes |
|---|---|---|---|
| Velodyne HDL-64E | ~10 Hz | `velodyne_points/data/*.bin`: float32 `x, y, z, reflectance` per point, ~120k points/scan | 64 lasers stacked over ~27° vertical; the head spins a full 360° horizontally. Per-scan `timestamps_start.txt` / `timestamps_end.txt`; **no per-point times** |
| OXTS RT3003 GPS/IMU | 10 Hz (synced) | `oxts/data/*.txt`: lat/lon/alt, roll/pitch/yaw, velocities, accelerations | Source of the car pose `T_world_body(t)` |
| Cameras (2 gray, 2 colour) | 10 Hz | `image_0x/data/*.png` | Triggered when the LiDAR faces forward (KITTI paper) |
| Calibration | — | `calib_imu_to_velo.txt`, `calib_velo_to_cam.txt`, `calib_cam_to_cam.txt` | `velo_to_cam` is the ground truth for O2 |

**Measured scan duration (drive 0005, all 154 scans):** min 0.1023 s, max 0.1041 s, mean 0.1033 s, i.e. ~9.7 Hz rather than exactly 10 Hz. The code therefore uses each scan's own `t_end − t_start`, never a hard-coded 0.1 s. Hard-coding would put the last points ~3 ms off (≈ 5 cm at 15 m/s), the same size as the effect being removed.

**What one point is.** One laser pulse: it fires, hits a surface, returns, and the sensor converts round-trip time + laser elevation + head azimuth into `p_lidar = [x; y; z]` (metres, LiDAR frame, at the instant of firing). `‖p_lidar‖` is range; `atan2(y, x)` is the head's azimuth; `reflectance` is return strength.

**In memory:** a scan is `std::vector<LidarPoint>`, a 1×N "struct array" in MATLAB terms. Each `LidarPoint` holds a fixed-size `Eigen::Vector3d p_lidar` (3×1), a `float reflectance` and a `double timestamp_sec`. N is set at runtime by the loader. The per-point struct layout suits deskew, where every point has its own time and pose. Whole-scan matrix maths can copy into an `Eigen::Matrix3Xd` (3×N) later if needed.

**Licence:** KITTI is CC BY-NC-SA 3.0 (non-commercial). Results built on it cite Geiger et al. (2013) ([§12](#12-references)).

---

## 4. Coordinate frames and naming

![Frames](docs/media/diagrams/02_frames.svg)

*Figure 2. The four frames and the three transforms between them. Only `T_world_body` changes over time; the other two are rigid mounts.*

| Frame | Attached to | Axes |
|---|---|---|
| `world` | The ground (origin at the first OXTS pose of a drive) | x/y horizontal, z up |
| `body` | OXTS GPS/IMU unit, moves with the car | x forward, y left, z up |
| `lidar` | Velodyne head | x forward, y left, z up |
| `camera` | Camera optical centre | x right, y down, z forward (optical convention) |

**Naming rule (same as Phase 1):** `T_a_b` maps a point from frame *b* into frame *a*: `p_a = T_a_b · p_b = R_a_b · p_b + p_a_b`. Frames read right to left and chain: `T_world_lidar = T_world_body · T_body_lidar`. Variables carry their frame in the name: `p_lidar`, `p_body`, `p_world`, `R_world_body`.

**Inverse without `.inverse()`.** For a rigid transform, `T_b_a` has rotation `R_a_bᵀ` and translation `−R_a_bᵀ · p_a_b`. The code always uses this form (a transpose, not a general matrix inversion), as in Phase 1.

---

## 5. Motion distortion and deskew

### 5.1 Why scans are distorted

![Skew concept](docs/media/skew_concept.png)

*Figure 3. Simulated 0.1 s clockwise sweep in a 30 m × 14 m courtyard while driving 15 m/s and turning 0.5 rad/s. **Left:** raw scan, every point treated as if measured at the scan end, so the walls are displaced and a 1.5 m gap opens at the seam behind the car. **Right:** after deskew the points lie on the true walls. Generated by [scripts/plot_skew_concept.py](scripts/plot_skew_concept.py).*

The head spins continuously in one direction (like a lighthouse, not back and forth). The driver cuts that endless rotation into one file per revolution at a fixed angle, the **seam**. Within one file:
- the first and last points were measured ~0.1 s apart;
- at 15 m/s the car moved ~1.5 m in that time;
- so each point was measured from a slightly different car pose.

Treating the whole scan as one snapshot gives sheared walls and a step at the seam. Two points almost touching on either side of the seam have times 0.1 s apart.

### 5.2 Per-point time from azimuth (`ComputePointTimes`, D2-1 ✅)

The head turns at a constant rate, one revolution per scan, so the angle travelled since the seam is proportional to time, like a clock hand.

| Step | Formula | Notes |
|---|---|---|
| 1. Guards | reject non-finite `t_start`, `t_end`, start angle; `t_end ≤ t_start`; any non-finite point | All checks run **before** any point is written |
| 2. Azimuth | `az = atan2(y, x)` ∈ (−π, π] | 0 = LiDAR +x (forward), +π/2 = left, ±π = behind |
| 3. Angle travelled since the seam | clockwise: `raw = start − az`; counter-clockwise: `raw = az − start` | Clockwise seen from above ⇒ azimuth decreases over time |
| 4. Wrap into [0, 2π) | `swept = fmod(raw, 2π)`; if `< 0` add 2π; if `≥ 2π` set 0 | C++ `fmod` keeps the sign of `raw`, unlike MATLAB `mod`. The last check catches −1e-17 + 2π rounding to exactly 2π |
| 5. Time | `s = swept / 2π`; `t_i = t_start + s · (t_end − t_start)` | *MATLAB:* `interp1([0 2*pi], [t_start t_end], swept)` |

**Worked example** (seam behind, `start = π`, clockwise, scan 0 → 0.1 s):

| Point | `az` | `start − az` | `swept` | `s` | `t_i` |
|---|---|---|---|---|---|
| left | +π/2 | π/2 | π/2 | 0.25 | 0.025 s |
| ahead | 0 | π | π | 0.50 | 0.050 s |
| right | −π/2 | 3π/2 | 3π/2 | 0.75 | 0.075 s |
| just left of behind | π − 0.01 | 0.01 | 0.01 | ≈ 0 | ≈ 0.000 s |
| just right of behind | −π + 0.01 | 2π − 0.01 | 2π − 0.01 | ≈ 1 | ≈ 0.100 s |

The seam angle and spin direction are `SweepConfig` parameters, so the function is correct for any sensor. KITTI's actual values are still to be confirmed ([§10](#10-status-open-questions-and-next-steps)).

### 5.3 Moving every point to one time (`DeskewScan`, D2-3)

![Deskew flow](docs/media/diagrams/03_deskew_flow.svg)

*Figure 4. Data flow for one scan: times first, guards, then a four-step frame chain per point.*

For each point *i* with time `t_i`, and one reference time `t_ref` (normally the scan end):

```
p_body     = R_body_lidar · p_lidar + p_body_lidar                    lidar → body (at t_i)
p_world    = R_world_body(t_i) · p_body + p_world_body(t_i)           body(t_i) → world
p_body_ref = R_world_body(t_ref)ᵀ · (p_world − p_world_body(t_ref))   world → body(t_ref)
p_lidar'   = R_lidar_body · p_body_ref + p_lidar_body                 body → lidar (at t_ref)
```

- **Poses:** `R_world_body(t)`, `p_world_body(t)` come from `PoseHistory::Query(t)`, which interpolates position linearly and orientation by slerp between OXTS samples.
- **Extrinsic:** `T_body_lidar` comes from `calib_imu_to_velo.txt` (inverted rigidly, §4). The synthetic tests use the identity.
- **Guards:** `t_ref` and **every** point's time must be finite and inside the `PoseHistory` range. This is checked in a read-only pass before any point is changed; otherwise the function returns `kInvalidMeasurement` with the scan untouched.
- **Cost:** two `Query` calls per point (a binary search over ≤ 512 poses each). That is cheap next to the maths; caching can come later if profiling says so.

**API** ([include/calib_core/deskew.hpp](include/calib_core/deskew.hpp)):

```cpp
struct LidarPoint  { Eigen::Vector3d p_lidar; float reflectance; double timestamp_sec; };
struct SweepConfig { double start_azimuth_rad; bool clockwise; };

ekf_core::Status ComputePointTimes(double t_start, double t_end, const SweepConfig& sweep,
                                   std::vector<LidarPoint>& points);
ekf_core::Status DeskewScan(const ekf_core::PoseHistory& history,
                            const Eigen::Isometry3d& T_body_lidar, double t_ref,
                            std::vector<LidarPoint>& points);
```

Both modify `points` in place, return `ekf_core::Status`, never throw, and leave `points` unchanged on error.

---

## 6. Validation

### 6.1 Unit tests (synthetic, exact answers)

[tests/test_deskew.cpp](tests/test_deskew.cpp) and [tests/test_smoke.cpp](tests/test_smoke.cpp), run under ASan/UBSan in CI.

| # | Test | Checks |
|---|---|---|
| 1 | `EkfCoreLinkTest.PoseHistoryIsUsable` | `ekf_core` v0.2.0 fetched, compiled, linked; midpoint query interpolates |
| 2 | `CounterClockwiseQuartersFromZeroStart` | +x, +y, −x, −y → 0, ¼, ½, ¾ of the sweep (catches a missing wrap) |
| 3 | `ClockwiseReversesOrder` | Same points, opposite spin |
| 4 | `HonoursNonZeroStartAzimuth` | Seam at +y |
| 5 | `IgnoresHeightAndRange` | Time depends on azimuth only |
| 6 | `AllTimesInsideScanWindow` | 360 points all in [t_start, t_end) |
| 7 | `EmptyScanIsOk` | Empty scan returns `kOk` |
| 8 | `RejectsInvalidScanTimesWithoutTouchingPoints` | Zero-length, reversed, NaN, Inf scan times |
| 9 | `RejectsNonFinitePointWithoutTouchingOthers` | One NaN point rejects the whole scan |

**Status:** 9/9 pass (Debug + sanitizers, Dec 27).

**Planned for D2-4 (`DeskewScan`):**
- known motion past a known wall: skewed before, residual ≈ 0 after;
- identity case: a stationary car leaves the points unchanged;
- rejection cases: `t_ref` or a point time outside the pose range, and NaN time, with the scan untouched.

### 6.2 Real-data metric: plane-fit residual (W3-D3)

1. **Pick a flat patch** in the scan (a box region on a wall or facade, or the road).
2. **Fit a least-squares plane.** Subtract the centroid; the plane normal is the eigenvector of the 3×3 point covariance with the smallest eigenvalue (`Eigen::SelfAdjointEigenSolver`, no inversion).
3. **Report the RMS point-to-plane distance**, i.e. how "thick" the surface looks.
4. **Compare raw vs deskewed** on the same patch, on drives 0001 and 0005.

**Done when:** deskewed residual < raw residual on every tested drive.

**Choosing the patch matters.** Deskew corrects displacement *along the direction the car moved* during the sweep. For straight driving on flat road, that displacement is horizontal, so it slides ground points along the ground without making the ground look thicker, and a road patch may barely change. Surfaces facing the direction of travel (walls and facades ahead or behind, especially near the seam) and segments with turning show the effect clearly. Patch selection will be checked on real scans before results are recorded.

---

## 7. Reuse of Phase 1 (`ekf_core`)

| What | How |
|---|---|
| `PoseHistory` (fixed 512-entry ring buffer, `Push` / `Query(t)` with lerp + slerp) | The pose source for deskew: fed with OXTS poses, queried ~120k times per scan |
| `ekf_core::Status` | Shared return codes (`kOk`, `kInvalidMeasurement`, …) |
| Delivery | `FetchContent` downloads the **public v0.2.0 release tarball**, pinned by `URL_HASH SHA256=30b7cdbd…d4bd` |

**Why a tarball, not `git clone`:** `ekf-fusion-engine` uses SHA-256 git object IDs, which common git clients and CI actions cannot clone. The tarball needs neither git nor a token, and the hash makes a changed download fail loudly.

**Why pinned, not "latest":** a pinned version makes every build of a given commit reproducible, and a push to `ekf-fusion-engine` cannot silently break this repo. Upgrading is a deliberate one-line change (URL + hash). For working on both repos at once, `-DFETCHCONTENT_SOURCE_DIR_EKF_CORE=/path/to/ekf-fusion-engine` overrides the download with a local checkout.

Because `ekf_core` is not the top-level project here, its CLI, tests, install rules and sanitizers are skipped automatically (`EKF_IS_TOP_LEVEL = OFF`).

---

## 8. Repository layout

```
lidar-camera-calib/
├── CMakeLists.txt              FetchContent ekf_core; calib_core library; test_calib
├── include/calib_core/
│   └── deskew.hpp              LidarPoint, SweepConfig, ComputePointTimes, DeskewScan
├── src/
│   └── deskew.cpp              maths (no file I/O)
├── tests/
│   ├── test_smoke.cpp          ekf_core link check
│   └── test_deskew.cpp         ComputePointTimes (8), DeskewScan (planned)
├── docker/Dockerfile           dev stage (Ubuntu 22.04, same toolchain as ekf-fusion-engine)
├── .devcontainer/              repo → /workspace, ~/datasets → /data
├── .github/workflows/ci.yml    build-and-test, lint
├── scripts/plot_skew_concept.py  Figure 3
├── docs/diagrams/*.mmd         Figure sources (Mermaid) → docs/media/diagrams/*.svg
└── .clang-format, .clang-tidy, .gitignore, .dockerignore
```

**Planned:** `apps/` for the KITTI loader and CLI (all file I/O lives there, never in `calib_core`), and `src/plane_fit.cpp`.

---

## 9. Build, container and CI

Commands (inside the Dev Container):

```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DENABLE_SANITIZERS=ON && cmake --build build
ctest --test-dir build --output-on-failure
clang-format -i src/*.cpp include/calib_core/*.hpp tests/*.cpp
```

**What is shared with `ekf-fusion-engine` and what differs:**

| Area | Same | Different |
|---|---|---|
| CMake | C++17, `compile_commands.json`, `-Wall -Wextra -Wpedantic -Werror`, ASan/UBSan in Debug, GoogleTest discovery | `FetchContent` of `ekf_core`. Sanitizers are PUBLIC on `calib_core` so the maths itself is instrumented. No install/export (nothing consumes this repo yet) |
| Docker | `dev` stage word for word, so Docker reuses its cached layers | No builder/runtime stages until there is an executable; OpenCV/PCL deferred until a week needs them |
| Dev Container | Same mounts, extensions, clangd settings | Name only |
| CI | Triggers, `APT_PACKAGES`, `build-and-test` | `lint` finds sources by search (no fixed folder list). No benchmark, MCAP or runtime-image jobs yet. No SHA-256 workarounds (this repo is SHA-1) |
| Static analysis | Same clang-tidy checks, warnings as errors | Header filter `include/calib_core` (fetched `ekf_core` headers are not re-linted) |

---

## 10. Status, open questions and next steps

### Status (Dec 27, 2026)

| Deliverable | State |
|---|---|
| **W3-D1** Repo building in CI with `ekf_core` v0.2.0 via FetchContent | ✅ Done (CI green on `70a904e`) |
| **W3-D2** Deskew module + unit test | D2-1 `ComputePointTimes` ✅ (9/9 tests); D2-3 `DeskewScan` in progress; D2-4 tests to follow |
| **W3-D3** Plane-fit residual on ≥ 2 KITTI drives | Not started (needs the KITTI loader + OXTS → pose conversion) |

### Open questions (to verify before W3-D3 uses real data)

1. **Are KITTI raw scans already motion-compensated?** If they are, raw-vs-deskewed differences on real data will be small, and W3-D3's comparison needs re-framing. To check in the KITTI raw devkit readme.
2. **Seam angle and spin direction** of KITTI's HDL-64E scans. Expected seam behind the car (cameras trigger when the laser faces forward, i.e. mid-scan) and clockwise spin, but not yet confirmed.
3. **Point ordering in the `.bin` files.** Not relied on (time comes from azimuth), but worth knowing for the loader.
4. **OXTS → `T_world_body`.** Lat/lon/alt + roll/pitch/yaw to a local metric frame; the KITTI devkit uses a Mercator projection anchored at the first frame.

### Next steps
1. D2-3: complete `DeskewScan` (skeleton in place). D2-4: its synthetic tests.
2. KITTI loader (`apps/`): `.bin` scans, timestamps, OXTS poses, `calib_imu_to_velo`.
3. Plane fit + residual; record before/after for drives 0001 and 0005 in README `## Results`, with the KITTI citation.
4. Tick W3 in the ROADMAP; Phase 2 exit (end of W5): deskew before/after GIF + convergence plot, tag `v0.1.0`.

---

## 11. Glossary

| Term | Meaning |
|---|---|
| **Extrinsic calibration** | The fixed rigid transform between two sensors (here `T_camera_lidar`) |
| **Targetless** | Calibration from natural scenes, no checkerboard or fiducial |
| **Azimuth** | Horizontal angle of a point around the sensor's z axis, `atan2(y, x)` |
| **Sweep / scan** | One full 360° revolution of the LiDAR head, one `.bin` file |
| **Seam** | The fixed angle where the driver cuts one sweep from the next |
| **Motion distortion (skew)** | Smearing caused by the sensor moving during a sweep |
| **Deskew** | Re-expressing all points of a sweep in the sensor frame at one reference time |
| **`t_ref`** | The reference time a scan is deskewed to (normally scan end) |
| **SE(3)** | The group of 3D rigid transforms (rotation + translation) |
| **Slerp** | Spherical linear interpolation between two orientations (quaternions) |
| **RANSAC** | Random sample consensus: fit a model while ignoring outliers |
| **Plane-fit residual** | RMS distance from points to their best-fit plane; lower = flatter, crisper surface |
| **OXTS** | The GPS/IMU unit on the KITTI car (Oxford Technical Solutions RT3003) |

---

## 12. References

1. A. Geiger, P. Lenz, C. Stiller, R. Urtasun, "Vision meets Robotics: The KITTI Dataset," *International Journal of Robotics Research*, 2013. Dataset: https://www.cvlibs.net/datasets/kitti/raw_data.php
2. Velodyne HDL-64E user manual (sensor geometry, rotation).
3. `ekf-fusion-engine` v0.2.0: `ekf_core`, `PoseHistory`. https://github.com/jamersoncolby/ekf-fusion-engine
4. Eigen 3 documentation: `Isometry3d`, `Quaternion::slerp`, `SelfAdjointEigenSolver`. https://eigen.tuxfamily.org
