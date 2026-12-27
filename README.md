# lidar-camera-calib

[![CI](https://github.com/jamersoncolby/lidar-camera-calib/actions/workflows/ci.yml/badge.svg)](https://github.com/jamersoncolby/lidar-camera-calib/actions/workflows/ci.yml)

C++17 LiDAR motion deskew and LiDAR–camera extrinsic calibration, evaluated on KITTI raw data.

Full design notes: [TECHNICALDOCUMENT.md](TECHNICALDOCUMENT.md).

It reuses [`ekf_core`](https://github.com/jamersoncolby/ekf-fusion-engine) (v0.2.0, fetched by CMake) for time-stamped pose interpolation (`PoseHistory`).

## Status

| Item | State |
|---|---|
| Build + CI with `ekf_core` v0.2.0 via FetchContent | ✅ Done (W3-D1) |
| Motion deskew + synthetic unit tests | ✅ Done (W3-D2) |
| Plane-fit residual before/after deskew on KITTI | ✅ Done (W3-D3), see Results |

## Build

Run inside the Dev Container (`.devcontainer/`, Ubuntu 22.04):

```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DENABLE_SANITIZERS=ON && cmake --build build
ctest --test-dir build --output-on-failure
```

Datasets are mounted from `~/datasets` on the host to `/data` in the container (KITTI at `/data/kitti`).

## Results

### LiDAR motion deskew on KITTI raw (W3)

Each Velodyne sweep takes ~0.1 s, and the car moves 0.5–1 m in that time, so raw scans are smeared. Deskewing moves every point through the car's pose at its own measurement time.

![Skew concept](docs/media/skew_concept.png)

*Simulated sweep: raw (left) vs deskewed (right). Real KITTI drives are slower, so the real effect is smaller.*

**Metric:** stack 5 consecutive scans in the world frame, cut into 0.5 m cubes, fit a plane in each cube (≥ 20 points), report the RMS point-to-plane residual. Thinner surfaces = lower residual.

| Drive | Scans | Raw median [cm] | Deskewed median [cm] | Change |
|---|---|---|---|---|
| 2011_09_26_drive_0001 | 1–5 | 1.43 | **1.28** | −10.5% |
| 2011_09_26_drive_0001 | 40–44 | 1.36 | **1.31** | −3.7% |
| 2011_09_26_drive_0005 | 1–5 | 2.16 | **1.98** | −8.3% |
| 2011_09_26_drive_0005 | 40–44 | 2.26 | **1.88** | −16.8% |

- Deskewing lowers the residual on every tested drive and window.
- **Timing model:** of four candidate seam/direction models, only *clockwise from behind the car* beats raw everywhere; the others are mostly worse than raw. This was settled from the data, since the devkit readme's "counter-clockwise" wording does not match it. Details and all four models: [TECHNICALDOCUMENT.md §6.3–6.4](TECHNICALDOCUMENT.md#63-which-timing-model-is-right).
- Reproduce: `./build-release/deskew_eval /data/kitti/2011_09_26/2011_09_26_drive_0005_sync /data/kitti/2011_09_26 40 5`

## Data and citation

Uses the [KITTI raw dataset](https://www.cvlibs.net/datasets/kitti/raw_data.php) (CC BY-NC-SA 3.0, non-commercial):

> A. Geiger, P. Lenz, C. Stiller, R. Urtasun, "Vision meets Robotics: The KITTI Dataset," *International Journal of Robotics Research (IJRR)*, 2013.
