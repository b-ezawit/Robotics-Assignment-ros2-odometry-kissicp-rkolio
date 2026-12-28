# Problems Encountered and Fixes

## 1. CMake Version Too Old for Sophus Build
- **Symptom:** `colcon build --packages-select kiss_icp` failed on Ubuntu 22.04 with a CMake version error from `Sophus` requiring `CMake >= 3.24` (Ubuntu 22.04 ships `3.22.1`).
- **Diagnosis:** `PRBonn/kiss-icp` builds `Sophus` via FetchContent/CMake, which checks `cmake_minimum_required(VERSION 3.24)`.
- **Fix:** Installed Kitware CMake `3.31.6` locally in `~/.local/cmake` and prepended it to `PATH` during `colcon build`.

## 2. Missing Per-Point Timestamps in KITTI `.bin` Scans
- **Symptom:** `kiss_icp_node` logged `[WARN] Field 't', 'timestamp', 'time_stamp', or 'time' does not exist. Disabling scan deskewing`.
- **Diagnosis:** KITTI Odometry `.bin` Velodyne files store `(x, y, z, intensity)` without per-point timestamps, whereas `kiss_icp_node` defaults to `data.deskew: True`.
- **Fix:** Set `data.deskew: False` explicitly in `config/kiss_icp_config.yaml`.

## 3. Bag Playback Rate and 89 Missed Frames (182 / 271 Poses)
- **Symptom:** Initial runs with `RATE=0.25` recorded only `182` of `271` poses (89 frames missed), inflating ATE RMSE to `4.0316 m` and RPE max to `12.3458 m`. Reducing `RATE` alone (`0.2` -> `218` poses, `0.1` -> `198` poses) did not eliminate the drops.
- **Diagnosis:** In `PRBonn/kiss-icp/ros/src/OdometryServer.cpp`, `pointcloud_sub_` uses `rclcpp::SensorDataQoS()` (`BEST_EFFORT`). Each KITTI `PointCloud2` scan is ~2 MB. Under WSL2's default kernel UDP receive buffer (`net.core.rmem_max = 212992`, ~208 KB) and FastDDS's default shared-memory transport, large `BEST_EFFORT` messages are dropped in transit regardless of playback rate.
- **Fix:**
  1. Increased WSL2 UDP socket buffers: `sudo sysctl -w net.core.rmem_max=26214400 net.core.rmem_default=26214400`.
  2. Set `export FASTDDS_BUILTIN_TRANSPORTS=UDPv4` in `scripts/run_kiss_icp.sh` while keeping `RATE=0.25`.
  - **Result:** Captured `270` of `271` poses (only 1 frame missed at startup), reducing ATE RMSE to `0.3215 m`.

## 4. Out-of-Order Timestamps in Exported TUM Trajectory
- **Symptom:** `evo_traj` reported `[ERROR] Can't plot speeds ... bad timestamps` and an inflated path length of `1062.46 m` (ground truth is `393.65 m`), with `evo_rpe` max error `6.23 m`.
- **Diagnosis:** `rosbag2_recorder` can flush cached messages to SQLite out of `header.stamp` order, and `scripts/bag_odom_to_tum.py` wrote poses in raw bag-iteration order without sorting.
- **Fix:** Updated `scripts/bag_odom_to_tum.py` to sort all poses by `header.stamp` before writing the `.tum` file.
  - **Result:** Path length matched ground truth (`393.54 m` vs `393.65 m`), and RPE RMSE dropped to `0.0230 m` (max `0.0641 m`).

## 5. `evo` Stalling on Headless Plot Export
- **Symptom:** Running `evo_ape` / `evo_rpe` with `--save_plot` in a non-interactive WSL2 shell stalled indefinitely.
- **Diagnosis:** Matplotlib attempted to initialize an interactive GUI backend or prompt on existing plot files.
- **Fix:** Set `MPLBACKEND=Agg` and removed existing PNGs prior to running `evo_ape`, `evo_rpe`, and `evo_traj`.
