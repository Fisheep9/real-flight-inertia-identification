#!/usr/bin/env bash
set -euo pipefail

if ! command -v rosbag >/dev/null 2>&1; then
  if [[ -f /opt/ros/noetic/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/noetic/setup.bash
  fi
fi

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
BAG_DIR=${BAG_DIR:-"$SCRIPT_DIR"}
BAG_NAME=${BAG_NAME:-"identification_$(date +%Y%m%d_%H%M%S)"}

mkdir -p "$BAG_DIR"

TOPICS=(
  # Estimator measurements: pose/velocity and raw accelerometer/gyroscope.
  /mavros/local_position/odom
  /mavros/odometry/in
  /mavros/odometry/out
  /mavros/imu/data_raw
  /mavros/imu/data

  # Actual motor RPM when provided by the ESC, plus command-side fallbacks.
  /mavros/esc_status
  /mavros/esc_telemetry
  /mavros/esc_info
  /mavros/rc/out
  /mavros/actuator_control
  /mavros/target_actuator_control

  # Flight segmentation, voltage and timestamp/frame diagnostics.
  /mavros/state
  /mavros/extended_state
  /mavros/battery
  /mavros/timesync_status
  /diagnostics
  /tf
  /tf_static
)

echo "Recording flight-identification data to $BAG_DIR/$BAG_NAME.bag"
printf '  %s\n' "${TOPICS[@]}"
echo "Press Ctrl-C to stop and finalize the bag."

exec rosbag record --lz4 -O "$BAG_DIR/$BAG_NAME.bag" "${TOPICS[@]}"
