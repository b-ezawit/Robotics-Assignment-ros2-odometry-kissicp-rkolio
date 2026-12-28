# ROS 2 Odometry: KISS-ICP & RKO-LIO

Replication and evaluation of **KISS-ICP** (`PRBonn/kiss-icp`) on **KITTI Odometry Sequence 04** in ROS 2 Humble, plus **Part 6: Additional analysis (parameter variation)** (Combination 2: KISS-ICP + RKO-LIO).

> **Benchmark note:** KISS-ICP (RA-L 2023) and RKO-LIO (arXiv:2509.06593 / RA-L 2026) do not share a common benchmark sequence in their published tables (RKO-LIO evaluates Oxford Spires, HeLiPR, DigiForests, and Leg-KILO). Therefore, **KITTI Odometry Sequence 04** (`2011_09_30_drive_0016_sync`, 271 scans, 393.65 m) from KISS-ICP is used here.

## Environment & Versions
- **Host / Kernel:** Windows WSL2 (`6.6.87.2-microsoft-standard-WSL2`)
- **OS:** Ubuntu 22.04.5 LTS
- **CPU / RAM:** Intel(R) Core(TM) i7-8665U CPU @ 1.90GHz (8 CPUs), 7.7 GiB RAM
- **ROS 2 Distribution:** ROS 2 Humble (`rmw_fastrtps_cpp`)
- **KISS-ICP Upstream:** `https://github.com/PRBonn/kiss-icp.git`
  - Commit: `1ffa7d7512f10bfc8b1185095011fa31184019e3`
  - Latest commit date (`git log -1 --format=%cd`): `Mon May 4 12:33:52 2026 +0200`
  - Status: unmodified authors' ROS 2 code (built with Kitware CMake `3.31.6`)
- **Non-Default Parameters (`config/kiss_icp_config.yaml`):**
  - `data.deskew: False` (default `True`; disabled because KITTI `.bin` scans store `(x, y, z, intensity)` without per-point timestamps)
  - `mapping.voxel_size: 1.0` (explicitly set to default `max_range / 100.0 = 1.0`)

## Repository Structure
- `config/kiss_icp_config.yaml` — KISS-ICP ROS 2 parameters
- `scripts/` — KITTI-to-bag, GT-to-TUM, runner, and bag-to-TUM export scripts
- `results/` — Baseline run (`kiss_icp_estimated.tum`, `evo_ate_rpe_summary.txt`, `ate_plot_map.png`, `rpe_plot_map.png`, `traj_plot_trajectories.png`, `traj_plot_xyz.png`) and `part6_parameter_variation/`
- `docs/problems.md` — Symptom, diagnosis, and fix log

## Reproduction Steps

1. **Build KISS-ICP** in `~/ros2_ws/src`:
   ```bash
   git clone https://github.com/PRBonn/kiss-icp.git
   cd ~/ros2_ws && source /opt/ros/humble/setup.bash
   colcon build --packages-select kiss_icp
   ```

2. **Increase WSL2 UDP Receive Buffer** (prevents `SensorDataQoS` packet drops on 2 MB `PointCloud2` scans):
   ```bash
   sudo sysctl -w net.core.rmem_max=26214400 net.core.rmem_default=26214400
   ```

3. **Prepare KITTI Sequence 04** (`data/` is gitignored):
   ```bash
   python3 scripts/kitti_to_ros2bag.py --kitti-dir data/kitti_04 --output data/kitti_04_bag
   python3 scripts/extract_gt_tum.py --poses data/poses/04.txt --calib data/calib.txt \
     --timestamps data/kitti_04/velodyne_points/timestamps.txt --output data/kitti_04_gt.tum
   ```

4. **Run KISS-ICP** (`RATE=0.25`, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` set in script):
   ```bash
   bash scripts/run_kiss_icp.sh false   # headless run + TUM export
   bash scripts/run_kiss_icp.sh true    # with RViz2 visualization
   ```

5. **Evaluate with `evo`**:
   ```bash
   source ~/evo_venv/bin/activate
   MPLBACKEND=Agg evo_ape tum data/kitti_04_gt.tum results/kiss_icp_estimated.tum -va --save_plot results/ate_plot.png
   MPLBACKEND=Agg evo_rpe tum data/kitti_04_gt.tum results/kiss_icp_estimated.tum -va --delta 1 --delta_unit m --save_plot results/rpe_plot.png
   MPLBACKEND=Agg evo_traj tum results/kiss_icp_estimated.tum --ref=data/kitti_04_gt.tum -va --plot_mode=xy --save_plot results/traj_plot.png
   ```

## Results Summary (KITTI Sequence 04, 270 / 271 Poses)
- **ATE RMSE (SE(3) aligned):** `0.321509 m` (mean `0.277491 m`, median `0.238127 m`, max `0.973005 m`)
- **RPE RMSE (1.0 m delta):** `0.023039 m` (mean `0.020461 m`, median `0.018460 m`, max `0.064127 m`)
- **Path length:** `393.54 m` (ground truth: `393.65 m`)
- **Plots:** `results/ate_plot_map.png`, `results/rpe_plot_map.png`, `results/traj_plot_trajectories.png`, `results/traj_plot_xyz.png`
- **RViz2 Screen Recording:** https://www.awesomescreenshot.com/video/59491205?key=9b3eaff58a63b9ac474e5a810b8094d6

### Part 6: Additional analysis (parameter variation) (`results/part6_parameter_variation/part6_summary.txt`)
| `mapping.voxel_size` | Trajectory File | Matched Poses | ATE RMSE (m) | RPE RMSE (m) | Median RPE (m) |
| :---: | :--- | :---: | :---: | :---: | :---: |
| `0.5` | `results/part6_parameter_variation/kiss_v05.tum` | 268 / 271 | `0.465366` | `0.303448` | `0.013784` |
| `1.0` (baseline) | `results/kiss_icp_estimated.tum` | 270 / 271 | `0.321509` | `0.023039` | `0.018460` |
| `2.0` | `results/part6_parameter_variation/kiss_v20.tum` | 271 / 271 | `0.373010` | `0.041078` | `0.032353` |

### RKO-LIO Note
`ros-humble-rko-lio` is available via `apt`, but RKO-LIO requires synchronized LiDAR + IMU data. The KITTI Odometry Sequence 04 dataset used here contains only `velodyne_points` (no `oxts` IMU), so RKO-LIO cannot run on this bag. To run RKO-LIO, use the full KITTI Raw `2011_09_30_drive_0016_sync` bundle (with `oxts/` IMU) or a sequence from Oxford Spires / HeLiPR.
