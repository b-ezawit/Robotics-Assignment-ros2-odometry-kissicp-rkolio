#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

VISUALIZE="${1:-true}"
RATE="${RATE:-0.25}"
LIDAR_TOPIC="${LIDAR_TOPIC:-/velodyne_points}"
CONFIG_FILE="${CONFIG_FILE:-${REPO_DIR}/config/kiss_icp_config.yaml}"
INPUT_BAG="${INPUT_BAG:-${REPO_DIR}/data/kitti_04_bag}"
ODOM_BAG="${ODOM_BAG:-${REPO_DIR}/data/kiss_odom_bag}"
TUM_OUT="${TUM_OUT:-${REPO_DIR}/results/kiss_icp_estimated.tum}"

source /opt/ros/humble/setup.bash
source "${HOME}/ros2_ws/install/setup.bash"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

if [ ! -d "${INPUT_BAG}" ]; then
    echo "ERROR: Input ROS 2 bag not found at ${INPUT_BAG}"
    exit 1
fi

rm -rf "${ODOM_BAG}"

echo "Launching KISS-ICP (visualize:=${VISUALIZE})..."
ros2 launch kiss_icp odometry.launch.py \
    topic:="${LIDAR_TOPIC}" \
    config_file:="${CONFIG_FILE}" \
    visualize:="${VISUALIZE}" &
LAUNCH_PID=$!

cleanup() {
    echo "Stopping KISS-ICP and recorder..."
    kill -INT "${REC_PID:-}" 2>/dev/null || true
    kill -INT "${LAUNCH_PID:-}" 2>/dev/null || true
    sleep 2
    kill -TERM "${REC_PID:-}" 2>/dev/null || true
    kill -TERM "${LAUNCH_PID:-}" 2>/dev/null || true
    pkill -TERM -f '[k]iss_icp_node' 2>/dev/null || true
    wait "${REC_PID:-}" 2>/dev/null || true
    wait "${LAUNCH_PID:-}" 2>/dev/null || true
}
trap cleanup EXIT

sleep 4

echo "Recording /kiss/odometry to ${ODOM_BAG}..."
ros2 bag record /kiss/odometry -o "${ODOM_BAG}" &
REC_PID=$!

sleep 3

echo "Playing ${INPUT_BAG} at rate ${RATE}..."
ros2 bag play "${INPUT_BAG}" --clock 1000.0 --rate "${RATE}"

sleep 2
cleanup
trap - EXIT

echo "Exporting /kiss/odometry to ${TUM_OUT}..."
python3 "${SCRIPT_DIR}/bag_odom_to_tum.py" \
    --bag "${ODOM_BAG}" \
    --topic /kiss/odometry \
    --output "${TUM_OUT}"

echo "Done! Trajectory saved to ${TUM_OUT}"
