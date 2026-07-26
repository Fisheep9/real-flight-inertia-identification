#!/usr/bin/env python3
import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag
import yaml


CONVERGENCE_TAIL_FRACTION = 0.15


def vec3(prefix, value):
    return {
        f"{prefix}_x": float(value.x),
        f"{prefix}_y": float(value.y),
        f"{prefix}_z": float(value.z),
    }


def find_parameter_topic(bag):
    candidates = [
        topic for topic, info in bag.get_type_and_topic_info().topics.items()
        if info.msg_type.endswith("/ParameterEstimates")
    ]
    if not candidates:
        raise RuntimeError("No ParameterEstimates topic found in bag")
    candidates.sort()
    return candidates[0]


def read_rows(bag_path, topic=None):
    rows = []
    with rosbag.Bag(str(bag_path)) as bag:
        topic = topic or find_parameter_topic(bag)
        first_time = None
        for _, msg, t in bag.read_messages(topics=[topic]):
            stamp = msg.header.stamp.to_sec() if msg.header.stamp.to_sec() > 0 else t.to_sec()
            if first_time is None:
                first_time = stamp
            row = {
                "elapsed_time_s": float(stamp - first_time),
                "bag_time_s": float(t.to_sec()),
                "header_stamp_s": float(msg.header.stamp.to_sec()),
                "m": float(msg.m),
                "I_x": float(msg.I.x),
                "I_y": float(msg.I.y),
                "I_z": float(msg.I.z),
            }
            row.update(vec3("r_BM", msg.r_BM))
            cov = list(msg.covariance)
            for i, value in enumerate(cov):
                row[f"covariance_{i}"] = float(value)
            rows.append(row)
    if not rows:
        raise RuntimeError(f"No messages found on {topic}")
    return topic, rows


def numeric_matrix(rows):
    keys = list(rows[0].keys())
    values = np.array([[float(row[key]) for key in keys] for row in rows], dtype=float)
    return keys, values


def finite_stats(rows):
    _, values = numeric_matrix(rows)
    return int(np.isnan(values).sum()), int(np.isinf(values).sum())


def unique_filter_rows(rows):
    unique = {}
    for row in rows:
        unique[row["elapsed_time_s"]] = row
    return [unique[key] for key in sorted(unique)]


def window_rows(rows, window, tail_fraction=None):
    filtered = unique_filter_rows(rows)
    start = float(filtered[0]["elapsed_time_s"])
    end = float(filtered[-1]["elapsed_time_s"])
    if window is not None:
        start = max(start, float(window[0]))
        end = min(end, float(window[1]))
    if tail_fraction is not None:
        start = end - tail_fraction * (end - start)
    selected = [row for row in filtered if start <= row["elapsed_time_s"] <= end]
    if not selected:
        raise RuntimeError(f"No parameter samples in analysis window [{start}, {end}]")
    return selected, (start, end)


def last_window_stats(rows, identification_window):
    tail, _ = window_rows(rows, identification_window, tail_fraction=0.1)
    fields = ["m", "I_x", "I_y", "I_z", "r_BM_x", "r_BM_y", "r_BM_z"]
    stats = {}
    for field in fields:
        values = np.array([row[field] for row in tail], dtype=float)
        mean = float(np.mean(values))
        std = float(np.std(values, ddof=0))
        stats[field] = {
            "mean": mean if math.isfinite(mean) else None,
            "std": std if math.isfinite(std) else None,
        }
    return stats


def convergence_stats(rows, identification_window, reference):
    evaluation, evaluation_window = window_rows(
        rows, identification_window, tail_fraction=CONVERGENCE_TAIL_FRACTION
    )
    final = last_window_stats(rows, identification_window)
    t = np.array([row["elapsed_time_s"] for row in evaluation], dtype=float)
    duration = max(float(t[-1] - t[0]), 1.0e-9)
    result = {}
    for field in ("m", "I_x", "I_y", "I_z"):
        values = np.array([row[field] for row in evaluation], dtype=float)
        slope = float(np.polyfit(t, values, 1)[0]) if len(values) >= 2 else 0.0
        scale = max(abs(float(final[field]["mean"])), abs(float(reference.get(field, 0.0))), 1.0e-9)
        drift_percent = 100.0 * abs(slope) * duration / scale
        std_percent = 100.0 * float(np.std(values)) / scale
        result[field] = {
            "slope_per_s": slope,
            "relative_drift_percent": drift_percent,
            "relative_std_percent": std_percent,
            "converged": drift_percent <= 2.0 and std_percent <= 2.0,
        }
    return result, evaluation_window


def column(rows, field):
    return np.array([row[field] for row in rows], dtype=float)


def write_csv(rows, csv_path):
    fields = list(rows[0].keys())
    with csv_path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def timestamp_backwards_count(rows):
    t = column(rows, "elapsed_time_s")
    return int(np.sum(np.diff(t) < 0))


def excitation_window(bag_path, time_origin):
    active = []
    with rosbag.Bag(str(bag_path)) as bag:
        for _, msg, stamp in bag.read_messages(topics=["/paper_lissajous/setpoint"]):
            q = msg.pose.orientation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z),
            )
            if abs(msg.pose.position.x) + abs(msg.pose.position.y) > 0.02 or abs(yaw) > 0.02:
                # Replay bags are recorded at the current wall clock while the
                # messages retain the original simulation header time. Use the
                # message clock for both the estimate and excitation series.
                message_time = msg.header.stamp.to_sec()
                if message_time <= 0.0:
                    message_time = stamp.to_sec()
                active.append(message_time - time_origin)
    return (min(active), max(active)) if active else None


def source_excitation_window(bag_path, time_origin):
    with rosbag.Bag(str(bag_path)) as bag:
        topics = bag.get_type_and_topic_info().topics
        for topic in ("/position_cmd", "/paper_lissajous/setpoint"):
            if topic not in topics:
                continue
            stamps = [stamp.to_sec() - time_origin for _, _, stamp in bag.read_messages(topics=[topic])]
            if stamps:
                return (min(stamps), max(stamps)), topic
    return None, None


def metadata_window(path, time_origin):
    if path is None:
        return None
    with Path(path).open() as stream:
        metadata = json.load(stream)
    source_start = float(metadata["source_start_time"])
    return (
        source_start + float(metadata["takeoff_offset_s"]) - time_origin,
        source_start + float(metadata["landing_offset_s"]) - time_origin,
    )


def read_truth(path):
    if path is None:
        return {}
    with Path(path).open() as f:
        data = json.load(f)
    inertia = data["inertia_about_com_kg_m2"]
    center = data["center_of_mass_m"]
    return {
        "m": float(data["mass_kg"]),
        "I_x": float(inertia["I_x"]),
        "I_y": float(inertia["I_y"]),
        "I_z": float(inertia["I_z"]),
        "r_BM_x": float(center[0]),
        "r_BM_y": float(center[1]),
        "r_BM_z": float(center[2]),
    }


def read_reference_config(path):
    if path is None:
        return {}
    with Path(path).open() as stream:
        config = yaml.safe_load(stream)
    x0 = config["x0"]
    return {
        "m": float(x0["m"]),
        "I_x": float(x0["I"]["x"]),
        "I_y": float(x0["I"]["y"]),
        "I_z": float(x0["I"]["z"]),
        "r_BM_x": float(x0["r_BM"]["x"]),
        "r_BM_y": float(x0["r_BM"]["y"]),
        "r_BM_z": float(x0["r_BM"]["z"]),
    }


def plot_series(rows, output_dir, reference, active_window, evaluation_window, final_stats, convergence):
    t = column(rows, "elapsed_time_s")
    plots = [
        ("mass.png", ["m"], "Mass estimate", "Mass [kg]"),
        ("inertia.png", ["I_x", "I_y", "I_z"], "Inertia estimate", "Inertia [kg m^2]"),
        ("center_of_mass.png", ["r_BM_x", "r_BM_y", "r_BM_z"], "Center of mass estimate", "Offset [m]"),
    ]
    for filename, fields, title, ylabel in plots:
        fig, ax = plt.subplots(figsize=(9, 5))
        failed = [field for field in fields if field in convergence and not convergence[field]["converged"]]
        for field in fields:
            line, = ax.plot(t, column(rows, field), label=f"{field} estimate")
            color = line.get_color()
            if field in reference:
                ax.axhline(
                    reference[field], color=color, linestyle="--", linewidth=1.3,
                    label=f"{field} reference = {reference[field]:.6g}",
                )
            final_mean = final_stats[field]["mean"]
            status = "converged" if convergence.get(field, {}).get("converged", False) else "NOT converged"
            ax.axhline(
                final_mean, color=color, linestyle="-.", linewidth=1.3,
                label=f"{field} final mean = {final_mean:.6g} ({status})",
            )
        if active_window is not None:
            ax.axvspan(*active_window, color="tab:blue", alpha=0.07, label="identification window")
        if evaluation_window is not None:
            ax.axvspan(*evaluation_window, color="tab:orange", alpha=0.12, label="convergence check (last 15%)")
        ax.set_xlim(float(t[0]), float(t[-1]))
        suffix = "CONVERGED" if not failed else "NOT CONVERGED: " + ", ".join(failed)
        ax.set_title(f"{title} — {suffix}")
        ax.set_xlabel("Elapsed time [s]")
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        summary = ["Final result (last 10% of ID window):"]
        summary.extend(f"{field} = {final_stats[field]['mean']:.6g}" for field in fields)
        ax.text(
            0.99, 0.02, "\n".join(summary), transform=ax.transAxes,
            ha="right", va="bottom", fontsize="small",
            bbox={"boxstyle": "round", "facecolor": "white", "alpha": 0.85},
        )
        ax.legend(loc="upper left", fontsize="small")
        fig.tight_layout()
        fig.savefig(output_dir / filename, dpi=150)
        plt.close(fig)

    if active_window is not None:
        start = max(float(t[0]), float(active_window[0]))
        end = min(float(t[-1]), float(active_window[1]))
        active_mask = (t >= start) & (t <= end)
        if np.count_nonzero(active_mask) >= 2:
            fig, ax = plt.subplots(figsize=(9, 5))
            ax.plot(t[active_mask], column(rows, "m")[active_mask], label="m estimate")
            if "m" in reference:
                ax.axhline(
                    reference["m"], color="tab:blue", linestyle="--", linewidth=1.5,
                    label=f"m reference = {reference['m']:.6g}",
                )
            ax.axhline(
                final_stats["m"]["mean"], color="tab:blue", linestyle="-.", linewidth=1.3,
                label=f"m final mean = {final_stats['m']['mean']:.6g}",
            )
            ax.axvspan(*evaluation_window, color="tab:orange", alpha=0.12, label="convergence check")
            ax.set_xlim(start, end)
            ax.set_title("Mass estimate during active excitation (zoom)")
            ax.set_xlabel("Elapsed time [s]")
            ax.set_ylabel("Mass [kg]")
            ax.grid(True, alpha=0.3)
            ax.legend()
            fig.tight_layout()
            fig.savefig(output_dir / "mass_excitation_zoom.png", dpi=150)
            plt.close(fig)

    cov_fields = [c for c in rows[0].keys() if c.startswith("covariance_")]
    fig, ax = plt.subplots(figsize=(10, 5))
    for field in cov_fields:
        ax.plot(t, column(rows, field), label=field)
    ax.set_title("Parameter covariance entries")
    ax.set_xlabel("Elapsed time [s]")
    ax.set_ylabel("Covariance")
    ax.grid(True, alpha=0.3)
    if active_window is not None:
        ax.axvspan(*active_window, color="tab:blue", alpha=0.07, label="identification window")
    if evaluation_window is not None:
        ax.axvspan(*evaluation_window, color="tab:orange", alpha=0.12, label="convergence check")
    if cov_fields:
        ax.legend(ncol=3, fontsize="small", loc="upper right")
    fig.tight_layout()
    fig.savefig(output_dir / "covariance.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag")
    parser.add_argument("--topic")
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--truth", help="SDF truth JSON to draw as dashed reference lines")
    parser.add_argument("--reference-config", help="Estimator YAML whose x0 values are plotted as references")
    parser.add_argument("--source-bag", help="Original flight bag used to locate the commanded excitation window")
    parser.add_argument("--replay-metadata", help="Replay metadata JSON used as an airborne-window fallback")
    args = parser.parse_args()

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    topic, rows = read_rows(Path(args.bag), args.topic)
    reference = read_truth(args.truth)
    reference.update(read_reference_config(args.reference_config))
    time_origin = rows[0]["header_stamp_s"] or rows[0]["bag_time_s"]
    active_window = None
    excitation_topic = None
    if args.source_bag:
        active_window, excitation_topic = source_excitation_window(Path(args.source_bag), time_origin)
    if active_window is None:
        active_window = excitation_window(Path(args.bag), time_origin)
        excitation_topic = "/paper_lissajous/setpoint" if active_window is not None else None
    if active_window is None:
        active_window = metadata_window(args.replay_metadata, time_origin)
        excitation_topic = "/mavros/extended_state" if active_window is not None else None

    plot_bounds = (float(rows[0]["elapsed_time_s"]), float(rows[-1]["elapsed_time_s"]))
    if active_window is None:
        identification_window = plot_bounds
    else:
        identification_window = (
            max(plot_bounds[0], float(active_window[0])),
            min(plot_bounds[1], float(active_window[1])),
        )
    final_stats = last_window_stats(rows, identification_window)
    convergence, evaluation_window = convergence_stats(rows, identification_window, reference)
    nan_count, inf_count = finite_stats(rows)
    csv_path = output_dir / "parameter_estimates.csv"
    write_csv(rows, csv_path)
    plot_series(
        rows, output_dir, reference, identification_window, evaluation_window,
        final_stats, convergence,
    )

    reference_error = {}
    for field in ("m", "I_x", "I_y", "I_z"):
        if field in reference and abs(reference[field]) > 0.0:
            reference_error[field] = 100.0 * (final_stats[field]["mean"] - reference[field]) / abs(reference[field])

    statistics = {
        "topic": topic,
        "sample_count": int(len(rows)),
        "duration_s": float(rows[-1]["elapsed_time_s"] - rows[0]["elapsed_time_s"]),
        "identification_window_s": list(identification_window),
        "identification_window_source": excitation_topic,
        "convergence_evaluation_window_s": list(evaluation_window),
        "last_10_percent": final_stats,
        "convergence": convergence,
        "mass_and_inertia_converged": all(convergence[field]["converged"] for field in ("m", "I_x", "I_y", "I_z")),
        "reference": reference,
        "final_mean_reference_error_percent": reference_error,
        "nan_count": nan_count,
        "inf_count": inf_count,
        "finite_check_passed": nan_count == 0 and inf_count == 0,
        "timestamp_backwards_count": timestamp_backwards_count(rows),
    }
    with (output_dir / "statistics.json").open("w") as f:
        json.dump(statistics, f, indent=2, sort_keys=True, allow_nan=False)
    print(json.dumps(statistics, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
