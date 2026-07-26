#!/usr/bin/env python3
import argparse
import json
import math
from pathlib import Path

import numpy as np
import rosbag
import yaml


def flight_window(bag, start_time):
    takeoff = None
    for _, msg, stamp in bag.read_messages(topics=["/mavros/extended_state"]):
        elapsed = stamp.to_sec() - start_time
        if msg.landed_state == 2 and takeoff is None:
            takeoff = elapsed
        elif takeoff is not None and msg.landed_state != 2:
            return takeoff, elapsed
    raise RuntimeError("Could not find a complete airborne window")


def smooth(values, window):
    kernel = np.hanning(window)
    kernel /= kernel.sum()
    return np.column_stack([
        np.convolve(values[:, axis], kernel, mode="same")
        for axis in range(values.shape[1])
    ])


def load_rotors(config_path):
    with Path(config_path).open() as stream:
        config = yaml.safe_load(stream)
    rotors = []
    for index in range(1, 5):
        rotor = config["multirotor"][f"rotor{index}"]
        rotation = np.asarray(rotor["R"], dtype=float).reshape(3, 3)
        rotors.append({
            "kf": float(rotor["kf"]),
            "km": float(rotor["km"]),
            "position": np.asarray(rotor["t"], dtype=float),
            "direction": rotation @ np.array([0.0, 0.0, 1.0]),
        })
    reference = config["x0"]
    return rotors, {
        "mass_kg": float(reference["m"]),
        "inertia_kg_m2": [
            float(reference["I"][axis]) for axis in ("x", "y", "z")
        ],
        "center_of_mass_m": [
            float(reference["r_BM"][axis]) for axis in ("x", "y", "z")
        ],
    }


def main():
    parser = argparse.ArgumentParser(description="Analyze real-flight excitation and rigid-body inertia")
    parser.add_argument("input_bag")
    parser.add_argument("--config", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--ukf-statistics")
    args = parser.parse_args()

    rotors, reference = load_rotors(args.config)
    esc_time, rpm = [], []
    imu_time, gyro, accel = [], [], []

    with rosbag.Bag(args.input_bag) as bag:
        start_time = bag.get_start_time()
        takeoff, landing = flight_window(bag, start_time)
        for topic, msg, stamp in bag.read_messages(topics=["/mavros/esc_status", "/mavros/imu/data_raw"]):
            elapsed = stamp.to_sec() - start_time
            if topic == "/mavros/esc_status" and len(msg.esc_status) >= 4:
                esc_time.append(elapsed)
                rpm.append([esc.rpm for esc in msg.esc_status[:4]])
            elif topic == "/mavros/imu/data_raw":
                imu_time.append(elapsed)
                gyro.append([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
                accel.append([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])

    esc_time = np.asarray(esc_time)
    rpm = np.asarray(rpm, dtype=float)
    imu_time = np.asarray(imu_time)
    gyro = np.asarray(gyro, dtype=float)
    accel = np.asarray(accel, dtype=float)
    omega_squared = np.square(rpm * 2.0 * math.pi / 60.0)

    force = np.zeros((len(rpm), 3))
    moment = np.zeros((len(rpm), 3))
    center_of_mass = np.asarray(reference["center_of_mass_m"])
    for index, rotor in enumerate(rotors):
        rotor_force = rotor["kf"] * omega_squared[:, index, None] * rotor["direction"]
        force += rotor_force
        moment += np.cross(rotor["position"] - center_of_mass, rotor_force)
        moment += rotor["km"] * omega_squared[:, index, None] * rotor["direction"]

    force_at_imu = np.column_stack([
        np.interp(imu_time, esc_time, force[:, axis]) for axis in range(3)
    ])
    margin_start = takeoff + 1.0
    margin_end = landing - 1.0
    fit_mask = (imu_time >= margin_start) & (imu_time <= margin_end)
    thrust = force_at_imu[fit_mask, 2]
    measured_accel = accel[fit_mask, 2]
    inverse_mass = float(np.dot(thrust, measured_accel) / np.dot(thrust, thrust))
    mass_estimate = 1.0 / inverse_mass

    candidates = []
    for window in (9, 15, 21, 31, 41):
        filtered_gyro = smooth(gyro, window)
        gyro_dot = np.column_stack([
            np.gradient(filtered_gyro[:, axis], imu_time) for axis in range(3)
        ])
        for lag in (-0.05, -0.02, 0.0, 0.02, 0.05):
            moment_at_imu = np.column_stack([
                np.interp(imu_time - lag, esc_time, moment[:, axis]) for axis in range(3)
            ])
            wx, wy, wz = filtered_gyro[fit_mask].T
            dwx, dwy, dwz = gyro_dot[fit_mask].T
            matrix = np.zeros((3 * len(wx), 3))
            target = np.zeros(3 * len(wx))
            matrix[0::3] = np.column_stack([dwx, -wy * wz, wy * wz])
            matrix[1::3] = np.column_stack([wz * wx, dwy, -wz * wx])
            matrix[2::3] = np.column_stack([-wx * wy, wx * wy, dwz])
            target[0::3] = moment_at_imu[fit_mask, 0]
            target[1::3] = moment_at_imu[fit_mask, 1]
            target[2::3] = moment_at_imu[fit_mask, 2]
            inertia, _, _, singular_values = np.linalg.lstsq(matrix, target, rcond=None)
            prediction = matrix @ inertia
            candidates.append({
                "smoothing_window_samples": window,
                "rpm_to_gyro_lag_s": lag,
                "inertia_kg_m2": inertia.tolist(),
                "torque_rmse_Nm": float(np.sqrt(np.mean(np.square(prediction - target)))),
                "condition_number": float(singular_values[0] / singular_values[-1]),
            })

    positive = [candidate for candidate in candidates if min(candidate["inertia_kg_m2"]) > 0.0]
    if not positive:
        raise RuntimeError("Rigid-body regression produced no positive diagonal inertia solution")
    positive.sort(key=lambda candidate: candidate["torque_rmse_Nm"])
    best = positive[0]
    near_best = [
        candidate for candidate in positive
        if candidate["torque_rmse_Nm"] <= 1.15 * best["torque_rmse_Nm"]
    ]
    inertia_set = np.asarray([candidate["inertia_kg_m2"] for candidate in near_best])
    top_candidates = positive[:min(10, len(positive))]
    top_inertia = np.asarray([candidate["inertia_kg_m2"] for candidate in top_candidates])
    airborne_gyro = gyro[(imu_time >= takeoff) & (imu_time <= landing)]
    gyro_rms = np.sqrt(np.mean(np.square(airborne_gyro), axis=0))
    reference_inertia = np.asarray(reference["inertia_kg_m2"])
    best_inertia = np.asarray(best["inertia_kg_m2"])
    unreliable_axes = []
    for axis, name in enumerate(("Ix", "Iy", "Iz")):
        outside_reference_scale = not (0.25 * reference_inertia[axis] <= best_inertia[axis] <= 4.0 * reference_inertia[axis])
        candidate_spread = top_inertia[:, axis].max() / max(top_inertia[:, axis].min(), 1.0e-12)
        weak_excitation = gyro_rms[axis] < 0.2
        if outside_reference_scale or candidate_spread > 4.0 or weak_excitation:
            unreliable_axes.append(name)

    result = {
        "input_bag": str(Path(args.input_bag).resolve()),
        "airborne_window_s": [takeoff, landing],
        "airborne_duration_s": landing - takeoff,
        "rates_hz": {
            "esc_status": float(1.0 / np.median(np.diff(esc_time))),
            "imu_raw": float(1.0 / np.median(np.diff(imu_time))),
        },
        "gyro_rms_rad_s": gyro_rms.tolist(),
        "reference": reference,
        "thrust_regression_mass_kg": mass_estimate,
        "thrust_regression_mass_error_percent": 100.0 * (mass_estimate - reference["mass_kg"]) / reference["mass_kg"],
        "rigid_body_regression_best": best,
        "rigid_body_reference_error_percent": (100.0 * (best_inertia - reference_inertia) / reference_inertia).tolist(),
        "near_best_solution_count": len(near_best),
        "near_best_inertia_range_kg_m2": {
            "minimum": inertia_set.min(axis=0).tolist(),
            "maximum": inertia_set.max(axis=0).tolist(),
        },
        "top_candidate_inertia_range_kg_m2": {
            "minimum": top_inertia.min(axis=0).tolist(),
            "maximum": top_inertia.max(axis=0).tolist(),
        },
        "unreliable_inertia_axes": unreliable_axes,
    }
    if args.ukf_statistics:
        with Path(args.ukf_statistics).open() as stream:
            result["ukf_statistics"] = json.load(stream)

    output_path = Path(args.output)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w") as stream:
        json.dump(result, stream, indent=2, sort_keys=True, allow_nan=False)
    print(json.dumps(result, indent=2, sort_keys=True, allow_nan=False))


if __name__ == "__main__":
    main()
