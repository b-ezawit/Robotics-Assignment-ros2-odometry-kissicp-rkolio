#!/usr/bin/env python3
"""Convert KITTI Odometry ground-truth poses (cam0 frame) to TUM format in Velodyne frame."""

import argparse
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def parse_kitti_timestamp_sec(ts_str: str) -> float:
    date_part, frac_part = ts_str.strip().split(".")
    dt = datetime.strptime(date_part, "%Y-%m-%d %H:%M:%S").replace(tzinfo=timezone.utc)
    sec = int(dt.timestamp())
    nsec = int(frac_part.ljust(9, "0")[:9])
    return sec + nsec * 1e-9


def load_tr(calib_path: Path) -> np.ndarray:
    for line in calib_path.read_text().splitlines():
        if line.startswith("Tr:"):
            vals = np.fromstring(line.split(":", 1)[1], sep=" ").reshape(3, 4)
            tr = np.eye(4)
            tr[:3, :4] = vals
            return tr
    raise ValueError(f"Tr matrix not found in {calib_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert KITTI GT poses to TUM format.")
    parser.add_argument("--poses", required=True, help="Path to KITTI poses/04.txt")
    parser.add_argument("--calib", required=True, help="Path to KITTI sequences/04/calib.txt")
    parser.add_argument("--timestamps", required=True, help="Path to velodyne_points/timestamps.txt")
    parser.add_argument("--output", required=True, help="Output TUM file path")
    args = parser.parse_args()

    tr = load_tr(Path(args.calib))
    tr_inv = np.linalg.inv(tr)
    ts_lines = Path(args.timestamps).read_text().splitlines()
    pose_lines = Path(args.poses).read_text().splitlines()

    out_lines = []
    for idx, line in enumerate(pose_lines):
        t_cam0 = np.eye(4)
        t_cam0[:3, :4] = np.fromstring(line, sep=" ").reshape(3, 4)
        t_velo = tr_inv @ t_cam0 @ tr
        xyz = t_velo[:3, 3]
        quat = Rotation.from_matrix(t_velo[:3, :3]).as_quat()  # x, y, z, w
        t_sec = parse_kitti_timestamp_sec(ts_lines[idx])
        out_lines.append(
            f"{t_sec:.9f} {xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f} "
            f"{quat[0]:.6f} {quat[1]:.6f} {quat[2]:.6f} {quat[3]:.6f}"
        )

    Path(args.output).write_text("\n".join(out_lines) + "\n")
    print(f"Wrote {len(out_lines)} GT poses to {args.output}")


if __name__ == "__main__":
    main()
