"""Reproduce Phase 4 ten-run endpoint metrics and report figures.

Usage: python3 analyze_phase4.py INPUT_ROOT OUTPUT_DIR
INPUT_ROOT contains code/, logs/ground_truth.csv and the ten run CSVs.
Only the final tape endpoint is independent ground truth; intermediate plots
against the reference are explicitly tracking deviations, not true errors.
"""

import csv
import json
import math
import statistics
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def number(row, name):
    return float(row[name])


def series(rows, key):
    return np.asarray([number(row, key) for row in rows], dtype=float)


def mean(values):
    return float(statistics.mean(values))


def rmse(values):
    return math.sqrt(mean([value * value for value in values]))


def prepare(input_root):
    sys.path.insert(0, str(input_root / "code"))
    from experiment_config import (  # pylint: disable=import-outside-toplevel
        GOAL_X_M, GOAL_Y_M, ROBOT_CENTRE_TO_FRONT_M, TAG_X_M, TAG_Y_M,
    )
    from curved_reference import DURATION_S, sample  # pylint: disable=import-outside-toplevel

    config = (GOAL_X_M, GOAL_Y_M, TAG_X_M, TAG_Y_M, DURATION_S)
    ledger = read_csv(input_root / "logs" / "ground_truth.csv")
    expected = [f"run{i:02d}" for i in range(1, 11)]
    if sorted(g["run"] for g in ledger) != expected or len(ledger) != 10:
        raise ValueError("Ground truth must contain exactly run01 through run10")

    metrics = []
    trajectories = []
    for ground in sorted(ledger, key=lambda row: row["run"]):
        pilot_name = ground["pilot_csv"]
        if Path(pilot_name).name != pilot_name:
            raise ValueError("Pilot filenames must be basenames")
        rows = read_csv(input_root / "logs" / pilot_name)
        if not rows or rows[-1]["state"] != "GOAL_REACHED":
            raise ValueError(f"{ground['run']}: missing GOAL_REACHED")
        if ground["parallel"] != "yes":
            raise ValueError(f"{ground['run']}: parallel heading unconfirmed")
        last = rows[-1]
        if int(last["bearing_updates"]) < 1:
            raise ValueError(f"{ground['run']}: no camera correction")
        actual_x, actual_y = number(ground, "actual_x_m"), number(ground, "actual_y_m")
        derived_x = TAG_X_M - number(ground, "centre_to_box_cm") / 100
        derived_y = TAG_Y_M + number(ground, "left_of_tag_cm") / 100
        derived_gap = number(ground, "centre_to_box_cm") - 100 * ROBOT_CENTRE_TO_FRONT_M
        if (abs(actual_x - derived_x) > 5.1e-5
                or abs(actual_y - derived_y) > 5.1e-5
                or abs(number(ground, "front_gap_cm") - derived_gap) > 0.011):
            raise ValueError(f"{ground['run']}: tape coordinate conversion differs")

        active_rows = [r for r in rows if r["ekf_x_m"] and r["odom_x_m"]]
        if not active_rows or not np.all(np.diff(series(active_rows, "active_s")) >= 0):
            raise ValueError(f"{ground['run']}: invalid active trajectory")
        if abs(number(last, "sigma_x_m") - math.sqrt(number(last, "P_xx_m2"))) > 1e-8:
            raise ValueError(f"{ground['run']}: sigma_x differs from P")
        if abs(number(last, "sigma_y_m") - math.sqrt(number(last, "P_yy_m2"))) > 1e-8:
            raise ValueError(f"{ground['run']}: sigma_y differs from P")

        item = {
            "run": ground["run"], "pilot_csv": pilot_name,
            "stop": last["state"], "duration_s": number(last, "active_s"),
            "bearing_updates": int(last["bearing_updates"]),
            "pause_rows": sum(r["state"].startswith("PAUSE_") for r in rows),
            "tape_x_m": actual_x, "tape_y_m": actual_y,
            "front_gap_cm": number(ground, "front_gap_cm"),
            "odom_x_m": number(last, "odom_x_m"),
            "odom_y_m": number(last, "odom_y_m"),
            "odom_heading_rad": number(last, "odom_heading_rad"),
            "ekf_x_m": number(last, "ekf_x_m"),
            "ekf_y_m": number(last, "ekf_y_m"),
            "ekf_heading_rad": number(last, "ekf_heading_rad"),
            "sigma_x_m": number(last, "sigma_x_m"),
            "sigma_y_m": number(last, "sigma_y_m"),
            "tof_m": number(last, "tof_m"),
        }
        for method in ("odom", "ekf"):
            item[f"{method}_error_x_m"] = item[f"{method}_x_m"] - actual_x
            item[f"{method}_error_y_m"] = item[f"{method}_y_m"] - actual_y
            item[f"{method}_position_error_m"] = math.hypot(
                item[f"{method}_error_x_m"], item[f"{method}_error_y_m"]
            )
        item["goal_tape_error_m"] = math.hypot(actual_x - GOAL_X_M, actual_y - GOAL_Y_M)
        item["ekf_x_abs_error_over_sigma"] = abs(item["ekf_error_x_m"]) / item["sigma_x_m"]
        item["ekf_y_abs_error_over_sigma"] = abs(item["ekf_error_y_m"]) / item["sigma_y_m"]
        metrics.append(item)
        trajectories.append((ground["run"], active_rows))

    summary = {
        "runs": len(metrics), "goal_xy_m": [GOAL_X_M, GOAL_Y_M],
        "tag_xy_m": [TAG_X_M, TAG_Y_M], "reference_duration_s": DURATION_S,
        "mean_duration_s": mean(r["duration_s"] for r in metrics),
        "duration_range_s": [min(r["duration_s"] for r in metrics), max(r["duration_s"] for r in metrics)],
        "bearing_updates_mean": mean(r["bearing_updates"] for r in metrics),
        "bearing_updates_range": [min(r["bearing_updates"] for r in metrics), max(r["bearing_updates"] for r in metrics)],
        "total_pause_rows": sum(r["pause_rows"] for r in metrics),
        "front_gap_mean_cm": mean(r["front_gap_cm"] for r in metrics),
        "front_gap_range_cm": [min(r["front_gap_cm"] for r in metrics), max(r["front_gap_cm"] for r in metrics)],
        "goal_tape_mean_error_cm": 100 * mean(r["goal_tape_error_m"] for r in metrics),
        "goal_tape_max_error_cm": 100 * max(r["goal_tape_error_m"] for r in metrics),
        "tof_final_mean_m": mean(r["tof_m"] for r in metrics),
        "tof_final_range_m": [min(r["tof_m"] for r in metrics), max(r["tof_m"] for r in metrics)],
        "one_sigma_coverage_x": sum(r["ekf_x_abs_error_over_sigma"] <= 1 for r in metrics),
        "one_sigma_coverage_y": sum(r["ekf_y_abs_error_over_sigma"] <= 1 for r in metrics),
        "two_sigma_coverage_x": sum(r["ekf_x_abs_error_over_sigma"] <= 2 for r in metrics),
        "two_sigma_coverage_y": sum(r["ekf_y_abs_error_over_sigma"] <= 2 for r in metrics),
        "mean_sigma_x_cm": 100 * mean(r["sigma_x_m"] for r in metrics),
        "mean_sigma_y_cm": 100 * mean(r["sigma_y_m"] for r in metrics),
        "ekf_better_runs": sum(r["ekf_position_error_m"] < r["odom_position_error_m"] for r in metrics),
    }
    for method in ("odom", "ekf"):
        summary[method] = {
            "mean_endpoint_error_cm": 100 * mean(r[f"{method}_position_error_m"] for r in metrics),
            "endpoint_rmse_cm": 100 * rmse(r[f"{method}_position_error_m"] for r in metrics),
            "median_endpoint_error_cm": 100 * statistics.median(r[f"{method}_position_error_m"] for r in metrics),
            "max_endpoint_error_cm": 100 * max(r[f"{method}_position_error_m"] for r in metrics),
            "x_bias_cm": 100 * mean(r[f"{method}_error_x_m"] for r in metrics),
            "y_bias_cm": 100 * mean(r[f"{method}_error_y_m"] for r in metrics),
            "x_rmse_cm": 100 * rmse(r[f"{method}_error_x_m"] for r in metrics),
            "y_rmse_cm": 100 * rmse(r[f"{method}_error_y_m"] for r in metrics),
        }
    summary["mean_error_reduction_percent"] = 100 * (1 - summary["ekf"]["mean_endpoint_error_cm"] / summary["odom"]["mean_endpoint_error_cm"])
    summary["rmse_reduction_percent"] = 100 * (1 - summary["ekf"]["endpoint_rmse_cm"] / summary["odom"]["endpoint_rmse_cm"])
    return config, metrics, trajectories, summary, sample


def save_metrics(output, metrics, summary):
    with (output / "phase4_run_metrics.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(metrics[0]))
        writer.writeheader()
        writer.writerows(metrics)
    (output / "phase4_summary.json").write_text(json.dumps(summary, indent=2) + "\n")


def plots(output, config, metrics, trajectories, summary, sample):
    goal_x, goal_y, tag_x, tag_y, duration = config
    t_ref = np.linspace(0, duration, 401)
    ref = np.asarray([sample(t)[:2] for t in t_ref])
    cmap = plt.get_cmap("tab10")
    plt.rcParams.update({"figure.facecolor": "white", "axes.facecolor": "white", "savefig.facecolor": "white", "font.size": 10})

    fig, axes = plt.subplots(1, 2, figsize=(14, 5.2), sharex=True, sharey=True)
    for ax, method, title in zip(axes, ("odom", "ekf"), ("Odometry only", "Camera bearing EKF")):
        for index, (run, rows) in enumerate(trajectories):
            color = cmap(index)
            ax.plot(series(rows, f"{method}_x_m"), series(rows, f"{method}_y_m"),
                    color=color, alpha=0.9, linewidth=1.35, label=run)
            ax.scatter([number(rows[-1], f"{method}_x_m")],
                       [number(rows[-1], f"{method}_y_m")], s=13, color=color)
        ax.plot(ref[:, 0], ref[:, 1], "k--", linewidth=2, label="Planned curve")
        ax.scatter([r["tape_x_m"] for r in metrics], [r["tape_y_m"] for r in metrics],
                   color="purple", marker="*", s=54, label="Tape endpoints (approx.)", zorder=6)
        ax.scatter([goal_x], [goal_y], marker="x", s=95, color="black", label="Goal", zorder=7)
        ax.scatter([tag_x], [tag_y], marker="s", s=75, color="red", label="T3 on box", zorder=7)
        ax.set(title=title, xlabel="Forward x (m)", ylabel="Left y (m)", xlim=(-0.06, 2.48), ylim=(-0.08, 0.91))
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, alpha=0.25)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", bbox_to_anchor=(0.5, 0.04), ncol=7, fontsize=8, frameon=False)
    fig.suptitle("Phase 4: all ten estimated curved trajectories")
    fig.tight_layout(rect=(0, 0.15, 1, 0.95))
    fig.savefig(output / "phase4_trajectories.png", dpi=200)
    plt.close(fig)

    labels = [m["run"].replace("run", "") for m in metrics]
    indices = np.arange(10)
    odom_errors = np.asarray([100 * m["odom_position_error_m"] for m in metrics])
    ekf_errors = np.asarray([100 * m["ekf_position_error_m"] for m in metrics])
    fig, ax = plt.subplots(figsize=(10.5, 5.7))
    ax.bar(indices - 0.2, odom_errors, 0.38, color="#2378b5", label="Odometry only")
    ax.bar(indices + 0.2, ekf_errors, 0.38, color="#e58032", label="Camera bearing EKF")
    ax.axhline(summary["odom"]["mean_endpoint_error_cm"], color="#2378b5", linestyle=":", linewidth=1.5)
    ax.axhline(summary["ekf"]["mean_endpoint_error_cm"], color="#e58032", linestyle=":", linewidth=1.5)
    ax.set(xticks=indices, xticklabels=labels, xlabel="Counted run", ylabel="Euclidean endpoint error relative to tape (cm)",
           title="Endpoint position error in each run")
    ax.set_ylim(0, max(odom_errors) * 1.18)
    ax.grid(axis="y", alpha=0.25)
    ax.set_axisbelow(True)
    ax.legend(loc="upper left")
    fig.text(0.01, 0.012, "Tape coordinates are hand-measured approximations; dotted lines show group means.", fontsize=8)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(output / "phase4_endpoint_errors.png", dpi=200)
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2), sharex=True)
    for ax, axis, color in zip(axes, ("x", "y"), ("#e58032", "#8a56ab")):
        err = np.asarray([abs(m[f"ekf_error_{axis}_m"]) * 100 for m in metrics])
        sigma = np.asarray([m[f"sigma_{axis}_m"] * 100 for m in metrics])
        ax.bar(indices, err, width=0.65, color=color, label=f"|EKF {axis} − tape {axis}|")
        ax.plot(indices, sigma, "ko-", markersize=4, label=f"Reported σ{axis} = √P{axis}{axis}")
        ax.set(xticks=indices, xticklabels=labels, xlabel="Counted run", ylabel="Centimetres", title=f"Endpoint {axis} error and one-sigma uncertainty")
        ax.set_ylim(0, max(sigma) * 1.18)
        ax.grid(axis="y", alpha=0.25)
        ax.set_axisbelow(True)
        ax.legend(fontsize=8)
    fig.suptitle("Coordinate-wise endpoint uncertainty check (approximate tape reference)")
    fig.tight_layout()
    fig.savefig(output / "phase4_endpoint_uncertainty.png", dpi=200)
    plt.close(fig)

    t_grid = np.linspace(0, min(m["duration_s"] for m in metrics), 230)
    sigma_curves = {"x": [], "y": []}
    deviations = {"odom": [], "ekf": []}
    for _, rows in trajectories:
        times, unique_indices = np.unique(series(rows, "active_s"), return_index=True)
        for axis in ("x", "y"):
            sigma_curves[axis].append(np.interp(t_grid, times, series(rows, f"sigma_{axis}_m")[unique_indices]) * 100)
        for method in ("odom", "ekf"):
            deviations[method].append(np.interp(
                t_grid, times,
                np.hypot(series(rows, f"{method}_x_m") - series(rows, "ref_x_m"),
                         series(rows, f"{method}_y_m") - series(rows, "ref_y_m"))[unique_indices]
            ) * 100)

    fig, ax = plt.subplots(figsize=(10.2, 5.6))
    for axis, color in (("x", "#2378b5"), ("y", "#8a56ab")):
        curves = np.asarray(sigma_curves[axis])
        ax.plot(t_grid, curves.mean(axis=0), color=color, linewidth=2.2, label=f"Mean σ{axis}")
        ax.fill_between(t_grid, curves.min(axis=0), curves.max(axis=0), color=color, alpha=0.16, label=f"σ{axis} range")
    ax.set(xlabel="Active time (s)", ylabel="One-sigma coordinate uncertainty (cm)", title="EKF covariance propagation over the ten runs")
    ax.grid(True, alpha=0.25)
    ax.legend()
    fig.tight_layout()
    fig.savefig(output / "phase4_uncertainty_over_time.png", dpi=200)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(10.2, 5.7))
    for method, color, label in (("odom", "#2378b5", "Odometry only"), ("ekf", "#e58032", "Camera bearing EKF")):
        curves = np.asarray(deviations[method])
        for curve in curves:
            ax.plot(t_grid, curve, color=color, alpha=0.13, linewidth=0.8)
        ax.plot(t_grid, curves.mean(axis=0), color=color, linewidth=2.2, label=f"{label} mean")
        ax.fill_between(t_grid, np.percentile(curves, 10, axis=0), np.percentile(curves, 90, axis=0),
                        color=color, alpha=0.15)
    ax.set(xlabel="Active time (s)", ylabel="Estimated distance from planned reference (cm)",
           title="Tracking deviation of position estimates from the planned curve")
    ax.grid(True, alpha=0.25)
    ax.legend()
    fig.text(0.01, 0.012, "This is a reference deviation, not physical estimation error; tape ground truth exists only at the endpoints.", fontsize=8)
    fig.tight_layout(rect=(0, 0.045, 1, 1))
    fig.savefig(output / "phase4_reference_deviation.png", dpi=200)
    plt.close(fig)


def main():
    if len(sys.argv) != 3:
        raise SystemExit("Usage: analyze_phase4.py INPUT_ROOT OUTPUT_DIR")
    input_root, output = map(Path, sys.argv[1:])
    output.mkdir(parents=True, exist_ok=True)
    config, metrics, trajectories, summary, sample = prepare(input_root)
    save_metrics(output, metrics, summary)
    plots(output, config, metrics, trajectories, summary, sample)
    print(f"Audited {summary['runs']} counted runs and created metrics plus five figures in {output}")
    print("Mean endpoint error (cm): odom = %.3f, EKF = %.3f" %
          (summary["odom"]["mean_endpoint_error_cm"], summary["ekf"]["mean_endpoint_error_cm"]))
    print("One-sigma coordinate coverage: x = %s/10, y = %s/10" %
          (summary["one_sigma_coverage_x"], summary["one_sigma_coverage_y"]))


if __name__ == "__main__":
    main()
