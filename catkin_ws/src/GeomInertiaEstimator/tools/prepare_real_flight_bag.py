#!/usr/bin/env python3
import argparse
import json
import math
from pathlib import Path

import rosbag

from geom_inertia_estimator.msg import MotorRPM


ESC_TOPIC = "/mavros/esc_status"
IMU_TOPIC = "/mavros/imu/data_raw"
ODOM_TOPIC = "/mavros/odometry/in"
LANDED_TOPIC = "/mavros/extended_state"
RPM_TOPIC = "/real/esc_motor_speed"


def find_flight_window(bag, start_time):
    takeoff = None
    landing = None
    for _, msg, stamp in bag.read_messages(topics=[LANDED_TOPIC]):
        elapsed = stamp.to_sec() - start_time
        if msg.landed_state == 2 and takeoff is None:
            takeoff = elapsed
        elif takeoff is not None and msg.landed_state != 2:
            landing = elapsed
            break
    if takeoff is None or landing is None:
        raise RuntimeError("Could not find takeoff and landing transitions on /mavros/extended_state")
    return takeoff, landing


def main():
    parser = argparse.ArgumentParser(description="Prepare MAVROS flight data for inertia-estimator replay")
    parser.add_argument("input_bag")
    parser.add_argument("--output-bag", required=True)
    parser.add_argument("--metadata", required=True)
    args = parser.parse_args()

    input_path = Path(args.input_bag).resolve()
    output_path = Path(args.output_bag).resolve()
    metadata_path = Path(args.metadata).resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    metadata_path.parent.mkdir(parents=True, exist_ok=True)

    if output_path.exists():
        raise RuntimeError(f"Refusing to overwrite existing replay bag: {output_path}")

    with rosbag.Bag(str(input_path)) as source:
        topic_info = source.get_type_and_topic_info().topics
        missing = [topic for topic in (ESC_TOPIC, IMU_TOPIC, ODOM_TOPIC, LANDED_TOPIC) if topic not in topic_info]
        if missing:
            raise RuntimeError(f"Missing required topics: {', '.join(missing)}")

        source_start = source.get_start_time()
        takeoff, landing = find_flight_window(source, source_start)
        counts = {"odom": 0, "imu": 0, "rpm": 0}
        replay_start = None

        with rosbag.Bag(str(output_path), "w", compression=rosbag.Compression.LZ4) as replay:
            for topic, msg, stamp in source.read_messages(topics=[ODOM_TOPIC, IMU_TOPIC, ESC_TOPIC]):
                if replay_start is None:
                    replay_start = stamp.to_sec()
                if topic == ODOM_TOPIC:
                    replay.write(topic, msg, stamp)
                    counts["odom"] += 1
                elif topic == IMU_TOPIC:
                    replay.write(topic, msg, stamp)
                    counts["imu"] += 1
                elif len(msg.esc_status) >= 4:
                    converted = MotorRPM()
                    converted.header = msg.header
                    converted.rpm = [
                        int(round(max(0, esc.rpm) * 2.0 * math.pi / 60.0))
                        for esc in msg.esc_status[:4]
                    ]
                    replay.write(RPM_TOPIC, converted, stamp)
                    counts["rpm"] += 1

    replay_offset = replay_start - source_start
    metadata = {
        "source_bag": str(input_path),
        "replay_bag": str(output_path),
        "source_start_time": source_start,
        "takeoff_offset_s": takeoff,
        "landing_offset_s": landing,
        "airborne_duration_s": landing - takeoff,
        "play_start_s": max(0.0, takeoff - replay_offset - 0.5),
        "play_duration_s": landing - takeoff + 1.0,
        "counts": counts,
        "rpm_conversion": "mechanical RPM * 2*pi/60 -> rounded rad/s",
    }
    with metadata_path.open("w") as stream:
        json.dump(metadata, stream, indent=2, sort_keys=True)
    print(json.dumps(metadata, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
