#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 ]]; then
  echo "Usage: $0 /absolute/path/to/flight.bag" >&2
  exit 2
fi

PACKAGE_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
WORKSPACE=$(cd -- "$PACKAGE_ROOT/../.." && pwd)
PROJECT_ROOT=${PROJECT_ROOT:-"$(cd -- "$WORKSPACE/.." && pwd)"}
TOOLS_DIR="$PACKAGE_ROOT/tools"
INPUT_BAG=$(realpath "$1")
CONFIG_FILE=${CONFIG_FILE:-"$PACKAGE_ROOT/config/rl_8_inch_real_params.yaml"}
PLAY_RATE=${PLAY_RATE:-0.5}
ROS_MASTER_PORT=${ROS_MASTER_PORT:-$((12000 + $$ % 1000))}

if [[ ! -f "$INPUT_BAG" ]]; then
  echo "Input bag not found: $INPUT_BAG" >&2
  exit 1
fi
if [[ ! -x "$WORKSPACE/devel/lib/geom_inertia_estimator/geom_inertia_estimator" ]]; then
  echo "Estimator is not built. Run: cd $WORKSPACE && catkin_make" >&2
  exit 1
fi

BAG_STEM=$(basename "$INPUT_BAG" .bag)
RUN_ID=$(date +%Y%m%d_%H%M%S)
OUTPUT_DIR=${OUTPUT_DIR:-"$PROJECT_ROOT/results/real_flight/$BAG_STEM/run_$RUN_ID"}
LOG_DIR="$OUTPUT_DIR/logs"
REPLAY_BAG="$OUTPUT_DIR/replay_input.bag"
METADATA="$OUTPUT_DIR/replay_metadata.json"
PARAM_TOPIC=/quadrotor/geom_inertia_estimator/param_estimates

mkdir -p "$OUTPUT_DIR" "$LOG_DIR" "$PROJECT_ROOT/.ros-real-flight"

unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH
export PYTHONNOUSERSITE=1
export PATH=/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export ROS_MASTER_URI="http://127.0.0.1:$ROS_MASTER_PORT"
export ROS_IP=127.0.0.1
export ROS_HOME="$PROJECT_ROOT/.ros-real-flight"

# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1090
source "$WORKSPACE/devel/setup.bash"

echo "Input bag:  $INPUT_BAG"
echo "Output dir: $OUTPUT_DIR"
echo "Config:     $CONFIG_FILE"
echo "Play rate:  $PLAY_RATE"

sha256sum "$INPUT_BAG" > "$OUTPUT_DIR/input_bag.sha256"
rosbag info "$INPUT_BAG" > "$OUTPUT_DIR/input_bag_info.txt"
cp "$CONFIG_FILE" "$OUTPUT_DIR/used_config.yaml"

/usr/bin/python3 "$TOOLS_DIR/prepare_real_flight_bag.py" "$INPUT_BAG" \
  --output-bag "$REPLAY_BAG" --metadata "$METADATA" \
  > "$LOG_DIR/prepare.log"

PLAY_START=$(/usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["play_start_s"])' "$METADATA")
PLAY_DURATION=$(/usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["play_duration_s"])' "$METADATA")

pids=()
cleanup() {
  set +e
  for pid in "${pids[@]}"; do
    kill -INT "$pid" 2>/dev/null || true
  done
  sleep 2
  for pid in "${pids[@]}"; do
    kill -TERM "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

roscore -p "$ROS_MASTER_PORT" > "$LOG_DIR/roscore.log" 2>&1 &
pids+=("$!")
for _ in $(seq 1 80); do
  rosnode list >/dev/null 2>&1 && break
  sleep 0.25
done
rosnode list >/dev/null

roslaunch geom_inertia_estimator px4_estimator.launch \
  use_EKF:=0 record_all:=false \
  odom_topic:=/mavros/odometry/in \
  imu_topic:=/mavros/imu/data_raw \
  actuator_topic:=/real/esc_motor_speed actuator_msg_type:=rpm \
  config_file:="$CONFIG_FILE" > "$LOG_DIR/estimator.log" 2>&1 &
pids+=("$!")

for _ in $(seq 1 80); do
  rostopic list 2>/dev/null | grep -qx "$PARAM_TOPIC" && break
  sleep 0.25
done
rostopic list | grep -qx "$PARAM_TOPIC"

rosbag record -O "$OUTPUT_DIR/estimator_output.bag" "$PARAM_TOPIC" \
  > "$LOG_DIR/record.log" 2>&1 &
pids+=("$!")
sleep 1

echo "Replaying airborne window: start=$PLAY_START s, duration=$PLAY_DURATION s"
rosbag play "$REPLAY_BAG" --clock --rate "$PLAY_RATE" \
  --start "$PLAY_START" --duration "$PLAY_DURATION" \
  --topics /mavros/odometry/in /mavros/imu/data_raw /real/esc_motor_speed \
  > "$LOG_DIR/play.log" 2>&1
sleep 2

cleanup
trap - EXIT INT TERM

/usr/bin/python3 "$TOOLS_DIR/analyze_parameter_estimates.py" \
  "$OUTPUT_DIR/estimator_output.bag" --output-dir "$OUTPUT_DIR" \
  --reference-config "$CONFIG_FILE" --source-bag "$INPUT_BAG" \
  --replay-metadata "$METADATA" \
  > "$LOG_DIR/ukf_analysis.log"

/usr/bin/python3 "$TOOLS_DIR/analyze_real_flight.py" "$INPUT_BAG" \
  --config "$CONFIG_FILE" \
  --ukf-statistics "$OUTPUT_DIR/statistics.json" \
  --output "$OUTPUT_DIR/flight_analysis.json" \
  > "$LOG_DIR/flight_analysis.log"

echo
echo "Identification complete: $OUTPUT_DIR"
/usr/bin/python3 -c '
import json, sys
d = json.load(open(sys.argv[1]))
b = d["rigid_body_regression_best"]
u = d["ukf_statistics"]["last_10_percent"]
print("Airborne duration: {:.2f} s".format(d["airborne_duration_s"]))
print("ESC rate: {:.1f} Hz".format(d["rates_hz"]["esc_status"]))
print("Thrust-regression mass: {:.4f} kg".format(d["thrust_regression_mass_kg"]))
print("Rigid-body inertia: [" + ", ".join(f"{x:.8f}" for x in b["inertia_kg_m2"]) + "] kg m^2")
print("UKF tail mass: {:.4f} kg".format(u["m"]["mean"]))
print("UKF tail inertia: [{:.8f}, {:.8f}, {:.8f}] kg m^2".format(
    u["I_x"]["mean"], u["I_y"]["mean"], u["I_z"]["mean"]))
not_converged = [name for name, stats in d["ukf_statistics"]["convergence"].items() if not stats["converged"]]
if not_converged:
    print("WARNING: UKF parameters not converged: " + ", ".join(not_converged))
if d["unreliable_inertia_axes"]:
    print("WARNING: unreliable inertia axes: " + ", ".join(d["unreliable_inertia_axes"]))
' "$OUTPUT_DIR/flight_analysis.json"
