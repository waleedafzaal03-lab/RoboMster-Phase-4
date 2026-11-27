# RoboMaster Phase 4: EKF localization on a curved path

**Student:** Waleed Afzaal (g202525930)  
**Course:** Advance Robotics (SCE 672)  
**Instructor:** Dr Aamir Iqbal Bhatti

This repository contains the custom experiment code, recorded data, analysis code, and results for the RoboMaster EP Core Phase 4 experiment. The printed assignment specifies a straight route. **The course advisor confirmed the curved route used here.** The robot followed that curve to stop in front of a box bearing a fixed AprilTag T3.

The EKF state was `[x, y, heading]`. Consecutive ROS odometry poses supplied motion for prediction; the **camera bearing to T3** supplied the correction. Camera depth was logged, but was not an EKF measurement. A ToF reading slowed motion near the box and provided a separate emergency abort. Successful completion depended on the EKF position and heading goal test.

## Recorded geometry and filter settings

| Quantity | Value |
|---|---:|
| Robot starting centre and heading | `(0, 0) m`, facing positive `x` |
| Tag centre in floor coordinates | `(2.350, 0.700) m` |
| Planned robot-centre goal | `(2.005, 0.700) m` |
| Robot centre to front-body boundary | `0.145 m` |
| Planned front-to-box gap | `0.200 m` |
| Planned curve duration | `26 s` |
| Motion covariance `Q` | `diag(0.030², 0.040², 0.050²)` |
| Bearing variance `R` | `0.020² rad²` |
| Initial covariance `P₀` | `diag(0.020², 0.020², 0.035²)` |

These are the settings fixed for the ten counted trials. The geometry and tape readings were measured by hand, so their displayed decimal places are not a claim of millimetre accuracy.

## Contents

| Path | Contents |
|---|---|
| `code/` | Original custom Python source used for the physical experiment: curved reference, ROS pilot, bearing EKF, motion model, tag detection, safety logic, calibration check, plotting, and tape-entry tool. |
| `analysis/analyze_phase4.py` | Checks the ten trial logs and tape ledger, recalculates metrics, and generates the five comparison figures. |
| `analysis/write_task7_report.py` | Generates the supplementary results text from the calculated metrics. |
| `logs/run01_*.csv` through `run10_*.csv` | Ten counted run traces. Each has a final `GOAL_REACHED` row. |
| `logs/ground_truth.csv` | Separate hand-measured final-position ledger, linked to the counted logs by filename. |
| `logs/pilot*.csv`, `logs/preview*.csv`, `logs/stationary*.csv` | Preliminary and stationary checks; **excluded** from ten-run averages. |
| `results/phase4_run_metrics.csv` | Per-run endpoint estimates, signed errors, Euclidean errors, and final one-sigma values. |
| `results/phase4_summary.json` | Summary values calculated from the ten counted trials. |
| `results/Phase4_Task7_Report.md` | Supplementary human-readable results section. |
| `figures/` | Original planned-curve and pilot plots plus five colored final-analysis plots. |

The formal 15-page report and demonstration video are separate submission items; they are not included in this code/data archive. The original camera images were not stored in these logs, so the archive reproduces **the analysis from the recorded EKF and odometry traces**, not the original image detections or a frame-by-frame EKF replay.

## Results from the ten counted runs

| Metric against approximate tape endpoints | Odometry only | Bearing EKF |
|---|---:|---:|
| Mean Euclidean endpoint error | 10.01 cm | 2.37 cm |
| Euclidean endpoint RMSE | 11.79 cm | 2.39 cm |
| Largest endpoint error | 22.02 cm | 3.07 cm |

The EKF estimate was closer to the approximate tape endpoint in all 10 runs. The mean measured front-to-box gap was 19.73 cm. Final coordinate-wise one-sigma checks were 10/10 for `x` and 10/10 for `y`; this small, manually measured dataset does **not** prove statistically calibrated uncertainty. The physical trajectory between endpoints was not independently measured. Curves in `figures/` are planned or estimated trajectories.

## Reproduce the results

From the repository root, with Python, NumPy, and Matplotlib available:

```bash
python3 analysis/analyze_phase4.py . reproduced_results
```

The script verifies exactly ten ledger entries `run01`–`run10`, each final `GOAL_REACHED` state, at least one accepted bearing correction, tape-coordinate conversion, and `σx = √Pxx` and `σy = √Pyy`. It writes `phase4_run_metrics.csv`, `phase4_summary.json`, and five PNG figures to `reproduced_results/`. The checked-in versions are under `results/` and `figures/`.

For the supplementary results text:

```bash
python3 analysis/write_task7_report.py reproduced_results
```

No pandas dependency is needed. The analysis was produced with Python 3.14, NumPy 2.3.5, and Matplotlib 3.10.7.

## Robot software and safety

The original robot computer used ROS 2 Lyrical, its locally built **third-party `robomaster_ros` driver**, the RoboMaster Python SDK, `rclpy`, and OpenCV 4.10 with `cv2.aruco`. The driver and its original `rm_camera_calibration_720.yaml` were external dependencies and are **not** copied into this repository. The driver published `/odom`, `/camera/image_color`, `/camera/camera_info`, `/range_0`, and subscribed to `/cmd_vel`. It was run with AP connection, chassis/camera/ToF enabled, 720p resolution, and the matching 720p calibration file. Existing source on the experiment computer was at `~/ros2_ws/src/robomaster_ros/config/rm_camera_calibration_720.yaml`.

The custom pilot is `code/phase4_pilot.py`. Its `enable_motion` parameter defaults to `false`, in which mode it does not create a `/cmd_vel` publisher. Its safety checks and measured geometry are specific to this physical setup. Review them and the robot workspace before enabling motion in another setting.

## Code map

| Purpose | Source |
|---|---|
| Physical geometry, noise settings | `code/experiment_config.py` |
| Smooth curved reference | `code/curved_reference.py` |
| Odometry body-frame inputs | `code/phase4_pilot.py:126-159` |
| Euler motion and Jacobians `F, G` | `code/motion_model.py:12-49` |
| Bearing model, Jacobian `H`, gain, Joseph covariance update | `code/bearing_ekf.py:30-83` |
| Goal and bounded commands | `code/path_controller.py:23-70` |
| Normal stop, stale sensors, emergency ToF abort | `code/safety_logic.py:14-29` |
| Tape-to-floor-coordinate conversion | `code/record_endpoint.py:56-73` |

The optional assignment comparison with covariance propagation disabled was not performed.
