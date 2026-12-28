#!/usr/bin/env python3
"""Extract /kiss/odometry (nav_msgs/msg/Odometry) from a ROS 2 bag into TUM format."""

import argparse
from pathlib import Path

from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert ROS 2 odometry bag to TUM file.")
    parser.add_argument("--bag", required=True, help="Path to recorded ROS 2 bag directory")
    parser.add_argument("--topic", default="/kiss/odometry", help="Odometry topic name")
    parser.add_argument("--output", required=True, help="Output TUM file path")
    args = parser.parse_args()

    typestore = get_typestore(Stores.ROS2_HUMBLE)
    rows = []
    with Reader(Path(args.bag)) as reader:
        connections = [c for c in reader.connections if c.topic == args.topic]
        if not connections:
            raise RuntimeError(f"Topic {args.topic} not found in {args.bag}")
        for conn, _timestamp, rawdata in reader.messages(connections=connections):
            msg = typestore.deserialize_cdr(rawdata, conn.msgtype)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            rows.append((
                stamp,
                f"{stamp:.9f} {p.x:.6f} {p.y:.6f} {p.z:.6f} "
                f"{q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}",
            ))

    rows.sort(key=lambda item: item[0])
    lines = [line for _, line in rows]

    Path(args.output).parent.mkdir(parents=True, exist_ok=True)
    Path(args.output).write_text("\n".join(lines) + "\n")
    print(f"Wrote {len(lines)} estimated poses to {args.output}")


if __name__ == "__main__":
    main()
