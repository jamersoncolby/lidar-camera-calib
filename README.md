# lidar-camera-calib

[![CI](https://github.com/jamersoncolby/lidar-camera-calib/actions/workflows/ci.yml/badge.svg)](https://github.com/jamersoncolby/lidar-camera-calib/actions/workflows/ci.yml)

C++17 LiDAR motion deskew and LiDAR–camera extrinsic calibration, evaluated on KITTI raw data.

It reuses [`ekf_core`](https://github.com/jamersoncolby/ekf-fusion-engine) (v0.2.0, fetched by CMake) for time-stamped pose interpolation (`PoseHistory`).

## Status

| Item | State |
|---|---|
| Build + CI with `ekf_core` v0.2.0 via FetchContent | In progress (W3-D1) |
| Motion deskew + synthetic unit test | Planned (W3-D2) |
| Plane-fit residual before/after deskew on KITTI | Planned (W3-D3) |

## Build

Run inside the Dev Container (`.devcontainer/`, Ubuntu 22.04):

```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DENABLE_SANITIZERS=ON && cmake --build build
ctest --test-dir build --output-on-failure
```

Datasets are mounted from `~/datasets` on the host to `/data` in the container (KITTI at `/data/kitti`).
