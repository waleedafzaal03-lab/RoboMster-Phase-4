"""Write a paste-ready Phase 4 results section from audited metrics."""

import csv
import json
import sys
from pathlib import Path


def main():
    if len(sys.argv) != 2:
        raise SystemExit("Usage: write_task7_report.py RESULTS_DIR")
    folder = Path(sys.argv[1])
    summary = json.loads((folder / "phase4_summary.json").read_text())
    with (folder / "phase4_run_metrics.csv").open(newline="") as file:
        rows = list(csv.DictReader(file))

    lines = [
        "# Phase 4 Task 7 Ten Run Results",
        "",
        "This section compares odometry-only and camera-bearing EKF position estimates "
        "for ten robot runs on the curved route. The robot stopped in front of the "
        "T3 box in each run. A tape-measured endpoint provides an approximate "
        "reference for each comparison; it is not a continuous ground-truth track.",
        "",
        "## Experimental protocol",
        "",
        "The robot body centre was returned to the marked start (0, 0) before "
        "each run, with the same starting direction. The fixed T3 tag was on the "
        "box at (2.350, 0.700) m. The planned robot-centre goal was "
        "(2.005, 0.700) m, corresponding to a 20 cm front-body gap when the "
        "centre-to-front offset is 14.5 cm. A 26 s smooth reference produced a "
        "curved route and returned the final heading toward the initial direction. "
        "The instructor approved this curved route ending in front of the tag box "
        "for Phase 4.",
        "",
        "The state was [x, y, heading]. Consecutive odometry poses supplied body "
        "motion increments for prediction. The T3 image bearing supplied the EKF "
        "correction. Camera depth was logged but was not used in the EKF update. "
        "The distance sensor was used only to slow the robot near the box and "
        "as a 0.19 m emergency abort; GOAL_REACHED required the EKF position "
        "within 0.025 m and heading within 0.10 rad after at least 70% of the "
        "reference duration. The same filter settings and code were used for "
        "all ten counted runs. Preliminary short and full pilot runs were excluded.",
        "",
        "The pretrial motion-noise covariance was Q = diag(0.0009, 0.0016, "
        "0.0025) for body-frame velocity errors [vx, vy, wz]. The camera bearing "
        "variance was R = 0.0004 rad². Initial x and y standard deviations "
        "were 0.020 m, and initial heading standard deviation was 0.035 rad. "
        "These were fixed engineering choices, not values fit to the ten endpoints.",
        "",
        "### Estimation equations",
        "",
        "The prediction was x⁻ = f(x⁺, odometry increment) and "
        "P⁻ = F P⁺ Fᵀ + G Q Gᵀ. For a measured T3 bearing z and predicted "
        "bearing h(x⁻), the filter used innovation ν = wrap(z − h(x⁻)), "
        "S = H P⁻ Hᵀ + R, K = P⁻ Hᵀ/S, and x⁺ = x⁻ + Kν. "
        "It updated P with the Joseph expression "
        "P⁺ = (I − KH)P⁻(I − KH)ᵀ + K R Kᵀ.",
        "",
        "## Tape coordinates and error definition",
        "",
        "After each normal stop, the front body midpoint was measured relative "
        "to the marked 20 cm goal point. A forward offset toward the box was "
        "positive; left of the tag centreline was positive. The recorded "
        "centre-to-box distance dc and left offset dl gave "
        "x_tape = 2.350 − dc and y_tape = 0.700 + dl, with distances in metres. "
        "These tape values are approximate and share the same marked tag and "
        "goal geometry. The robot was visually parallel to its starting direction "
        "in all ten runs; heading was not independently measured numerically.",
        "",
        "For method m in run i, signed errors were "
        "ex = x̂m − x_tape and ey = ŷm − y_tape. "
        "The Euclidean endpoint error was di,m = √(ex² + ey²). "
        "Mean endpoint error is the average of di,m across ten runs. "
        "Endpoint RMSE is √[mean(di,m²)]. Both compare the final logged "
        "estimate at GOAL_REACHED with the later tape reading.",
        "",
        "## Per-run endpoints",
        "",
        "All positions are in metres. Endpoint errors and one-sigma uncertainties "
        "are in centimetres. Odom is raw odometry relative to the marked start; "
        "EKF is the camera-bearing-corrected estimate. The tape readings are "
        "shown to four decimal places to preserve the recorded values; this "
        "format does not imply tape accuracy to 0.1 mm.",
        "",
        "| Run | Tape x | Tape y | Odom x | Odom y | EKF x | EKF y | Odom error cm | EKF error cm | σx cm | σy cm |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in rows:
        fields = [row["run"]]
        fields += [f"{float(row[key]):.4f}" for key in ("tape_x_m", "tape_y_m")]
        fields += [f"{float(row[key]):.3f}" for key in
                   ("odom_x_m", "odom_y_m", "ekf_x_m", "ekf_y_m")]
        fields += [f"{100 * float(row[key]):.2f}" for key in
                   ("odom_position_error_m", "ekf_position_error_m", "sigma_x_m", "sigma_y_m")]
        lines.append("| " + " | ".join(fields) + " |")

    odom, ekf = summary["odom"], summary["ekf"]
    lines += [
        "",
        "## Summary of endpoint accuracy",
        "",
        "| Measure | Odometry only | Camera bearing EKF |",
        "|---|---:|---:|",
        f"| Mean Euclidean endpoint error | {odom['mean_endpoint_error_cm']:.2f} cm | {ekf['mean_endpoint_error_cm']:.2f} cm |",
        f"| Euclidean endpoint RMSE | {odom['endpoint_rmse_cm']:.2f} cm | {ekf['endpoint_rmse_cm']:.2f} cm |",
        f"| Worst Euclidean endpoint error | {odom['max_endpoint_error_cm']:.2f} cm | {ekf['max_endpoint_error_cm']:.2f} cm |",
        f"| Signed x bias, estimate minus tape | {odom['x_bias_cm']:+.2f} cm | {ekf['x_bias_cm']:+.2f} cm |",
        f"| Signed y bias, estimate minus tape | {odom['y_bias_cm']:+.2f} cm | {ekf['y_bias_cm']:+.2f} cm |",
        f"| y coordinate RMSE | {odom['y_rmse_cm']:.2f} cm | {ekf['y_rmse_cm']:.2f} cm |",
        "",
        f"The EKF had a smaller nominal endpoint error in {summary['ekf_better_runs']} "
        f"of 10 runs. Mean Euclidean endpoint error fell by "
        f"{summary['mean_error_reduction_percent']:.1f}% relative to odometry. "
        "The improvement was mainly lateral: raw odometry ended too far to "
        f"the right on average (signed y bias {odom['y_bias_cm']:+.2f} cm), "
        f"whereas the EKF mean y bias was {ekf['y_bias_cm']:+.2f} cm. "
        f"The EKF retained an x bias of {ekf['x_bias_cm']:+.2f} cm, so the "
        "camera correction did not remove every systematic error.",
        "",
        "## Stopping performance and camera availability",
        "",
        f"All ten runs reported GOAL_REACHED with no sensor-loss pause rows. "
        f"Active motion time averaged {summary['mean_duration_s']:.2f} s "
        f"(range {summary['duration_range_s'][0]:.2f}–{summary['duration_range_s'][1]:.2f} s). "
        f"The filter accepted an average of {summary['bearing_updates_mean']:.1f} "
        f"T3 bearings per run (range {summary['bearing_updates_range'][0]}–"
        f"{summary['bearing_updates_range'][1]}). The hand-measured front gap "
        f"averaged {summary['front_gap_mean_cm']:.2f} cm "
        f"(range {summary['front_gap_range_cm'][0]:.1f}–"
        f"{summary['front_gap_range_cm'][1]:.1f} cm). Final ToF averaged "
        f"{summary['tof_final_mean_m']:.3f} m "
        f"(range {summary['tof_final_range_m'][0]:.3f}–"
        f"{summary['tof_final_range_m'][1]:.3f} m), above the "
        "0.19 m emergency threshold. These values support that the normal "
        "goal test, rather than the emergency threshold, ended the counted runs.",
        "",
        "## Uncertainty and consistency check",
        "",
        "At each stop, the coordinate-wise one-sigma values were "
        "σx = √Pxx and σy = √Pyy. Their ten-run mean values were "
        f"{summary['mean_sigma_x_cm']:.2f} cm and "
        f"{summary['mean_sigma_y_cm']:.2f} cm. Relative to the approximate "
        f"tape endpoint, {summary['one_sigma_coverage_x']}/10 absolute x "
        f"differences were at most σx, and {summary['one_sigma_coverage_y']}/10 "
        "absolute y differences were at most σy. This check did not use the "
        "off-diagonal covariance, and no numeric tape uncertainty was measured. "
        "The 100% coordinate coverage in this small dataset is compatible with "
        "conservative uncertainty; it does not prove that the covariance is "
        "statistically calibrated or that intermediate poses are accurate.",
        "",
        "## Report figures",
        "",
        "- **Figure 7.1:** `phase4_trajectories.png`. Ten odometry-only and EKF "
        "curves against the planned path, with approximate tape endpoints. "
        "These are estimated trajectories; the tape gives final points only.",
        "- **Figure 7.2:** `phase4_endpoint_errors.png`. Paired endpoint "
        "Euclidean errors for all ten runs; dotted lines show mean errors.",
        "- **Figure 7.3:** `phase4_endpoint_uncertainty.png`. Absolute final "
        "x and y errors versus the reported one-sigma coordinate values.",
        "- **Figure 7.4:** `phase4_uncertainty_over_time.png`. Mean one-sigma "
        "position uncertainty during the curved motion; shading shows the "
        "minimum-to-maximum range across ten runs.",
        "- **Figure 7.5 (supplementary):** `phase4_reference_deviation.png`. "
        "Distance of each *estimate* from the planned curve over active time. "
        "This is tracking deviation, not physical estimation error.",
        "",
        "## Code and evidence to show the instructor",
        "",
        "| Process | File and exact lines | What to show |",
        "|---|---|---|",
        "| Goal and measured geometry | `code/experiment_config.py:16–29`, `code/record_endpoint.py:56–66` | Fixed T3 and goal coordinates; tape-to-floor conversion. |",
        "| Smooth curved reference | `code/curved_reference.py:10–32` | Cubic progress, lateral curve, heading, speed, turn rate. |",
        "| Odometry inputs | `code/phase4_pilot.py:126–159` | Consecutive odometry pose differences converted to body-frame motion. |",
        "| Motion prediction | `code/motion_model.py:12–49`, `code/bearing_ekf.py:30–34` | Euler state prediction, F and G, P propagation. |",
        "| T3 measurement and EKF correction | `code/phase4_pilot.py:161–183`, `code/bearing_ekf.py:37–83` | 720p tag detection, bearing model and H, wrapped innovation, gain, Joseph update. |",
        "| Goal control and safety | `code/path_controller.py:23–70`, `code/safety_logic.py:14–29`, `code/phase4_pilot.py:273–299` | Estimated-pose goal, bounded speed, tag/odom/ToF pauses, independent ToF abort and zero command. |",
        "| Trial CSV | `code/phase4_pilot.py:310–335`, `code/record_endpoint.py:27–73` | Both estimates, covariance, sensor updates, stop reason, and separate hand measurement. |",
        "",
        "Suggested screenshots are the T3 detection at 720p, a normal "
        "GOAL_REACHED terminal line, one start/goal layout photograph, and "
        "a tape photograph showing how the front goal offset was measured. "
        "Place the plotted PNGs beside the relevant result paragraphs. "
        "If a tape photograph was not taken for every run, do not imply that one was.",
        "",
        "## Limits of the claim",
        "",
        "The tape readings were made by hand relative to marked floor points; "
        "their resolution and placement uncertainty were not quantified. "
        "The shared tag and floor geometry can contribute systematic error "
        "to all ten tape coordinates. The logged final estimate is from the "
        "instant the stop was commanded, while the tape measurement was taken "
        "after the robot settled. Heading was judged visually. These limits "
        "do not change the observed comparison, but mean the reported centimetre "
        "values are approximate. Without continuous external position data, "
        "neither full-path estimation error nor covariance consistency along "
        "the entire trajectory was measured.",
        "",
    ]
    path = folder / "Phase4_Task7_Report.md"
    path.write_text("\n".join(lines))
    print("Wrote", path, "with", len(rows), "runs")


if __name__ == "__main__":
    main()
