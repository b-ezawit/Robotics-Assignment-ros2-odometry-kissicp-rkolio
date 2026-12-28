#!/usr/bin/env python3
"""Convert KITTI Raw Velodyne .bin scans + timestamps.txt to a ROS 2 bag."""

import argparse
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rosbag2_py
from builtin_interfaces.msg import Time
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


def parse_kitti_timestamp_ns(ts_str: str) -> int:
    """Parse KITTI timestamp 'YYYY-MM-DD HH:MM:SS.nnnnnnnnn' to epoch ns."""
    date_part, frac_part = ts_str.strip().split(".")
    dt = datetime.strptime(date_part, "%Y-%m-%d %H:%M:%S").replace(tzinfo=timezone.utc)
    sec = int(dt.timestamp())
    nsec = int(frac_part.ljust(9, "0")[:9])
    return sec * 1_000_000_000 + nsec


def make_pointcloud2(points: np.ndarray, stamp_ns: int, frame_id: str) -> PointCloud2:
    msg = PointCloud2()
    msg.header = Header()
    msg.header.stamp = Time(sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = points.shape[0]
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = 16 * points.shape[0]
    msg.is_dense = True
    msg.data = points.astype(np.float32).tobytes()
    return msg


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert KITTI Velodyne scans to ROS 2 bag.")
    parser.add_argument("--velodyne-dir", required=True, help="Path to velodyne_points directory")
    parser.add_argument("--output-bag", required=True, help="Output ROS 2 bag directory")
    parser.add_argument("--max-frames", type=int, default=271, help="Number of frames (Seq 04 = 271)")
    parser.add_argument("--topic", default="/velodyne_points", help="PointCloud2 topic name")
    parser.add_argument("--frame-id", default="velodyne", help="TF frame_id for PointCloud2")
    args = parser.parse_args()

    velo_dir = Path(args.velodyne_dir)
    ts_lines = (velo_dir / "timestamps.txt").read_text().splitlines()
    bin_files = sorted((velo_dir / "data").glob("*.bin"))[: args.max_frames]

    if len(bin_files) == 0:
        raise FileNotFoundError(f"No .bin files found in {velo_dir / 'data'}")

    storage_options = rosbag2_py.StorageOptions(uri=args.output_bag, storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )
    writer = rosbag2_py.SequentialWriter()
    writer.open(storage_options, converter_options)
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            name=args.topic,
            type="sensor_msgs/msg/PointCloud2",
            serialization_format="cdr",
        )
    )

    for idx, bin_path in enumerate(bin_files):
        stamp_ns = parse_kitti_timestamp_ns(ts_lines[idx])
        pts = np.fromfile(bin_path, dtype=np.float32).reshape(-1, 4)
        msg = make_pointcloud2(pts, stamp_ns, args.frame_id)
        writer.write(args.topic, serialize_message(msg), stamp_ns)

    print(f"Wrote {len(bin_files)} PointCloud2 frames to {args.output_bag}")


if __name__ == "__main__":
    main()
