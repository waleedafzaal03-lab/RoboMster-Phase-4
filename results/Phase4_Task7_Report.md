# Phase 4 Task 7 Ten Run Results

This section compares odometry-only and camera-bearing EKF position estimates for ten robot runs on the curved route. The robot stopped in front of the T3 box in each run. A tape-measured endpoint provides an approximate reference for each comparison; it is not a continuous ground-truth track.

## Experimental protocol

The robot body centre was returned to the marked start (0, 0) before each run, with the same starting direction. The fixed T3 tag was on the box at (2.350, 0.700) m. The planned robot-centre goal was (2.005, 0.700) m, corresponding to a 20 cm front-body gap when the centre-to-front offset is 14.5 cm. A 26 s smooth reference produced a curved route and returned the final heading toward the initial direction. The instructor approved this curved route ending in front of the tag box for Phase 4.

The state was [x, y, heading]. Consecutive odometry poses supplied body motion increments for prediction. The T3 image bearing supplied the EKF correction. Camera depth was logged but was not used in the EKF update. The distance sensor was used only to slow the robot near the box and as a 0.19 m emergency abort; GOAL_REACHED required the EKF position within 0.025 m and heading within 0.10 rad after at least 70% of the reference duration. The same filter settings and code were used for all ten counted runs. Preliminary short and full pilot runs were excluded.

The pretrial motion-noise covariance was Q = diag(0.0009, 0.0016, 0.0025) for body-frame velocity errors [vx, vy, wz]. The camera bearing variance was R = 0.0004 rad². Initial x and y standard deviations were 0.020 m, and initial heading standard deviation was 0.035 rad. These were fixed engineering choices, not values fit to the ten endpoints.

### Estimation equations

The prediction was x⁻ = f(x⁺, odometry increment) and P⁻ = F P⁺ Fᵀ + G Q Gᵀ. For a measured T3 bearing z and predicted bearing h(x⁻), the filter used innovation ν = wrap(z − h(x⁻)), S = H P⁻ Hᵀ + R, K = P⁻ Hᵀ/S, and x⁺ = x⁻ + Kν. It updated P with the Joseph expression P⁺ = (I − KH)P⁻(I − KH)ᵀ + K R Kᵀ.

## Tape coordinates and error definition

After each normal stop, the front body midpoint was measured relative to the marked 20 cm goal point. A forward offset toward the box was positive; left of the tag centreline was positive. The recorded centre-to-box distance dc and left offset dl gave x_tape = 2.350 − dc and y_tape = 0.700 + dl, with distances in metres. These tape values are approximate and share the same marked tag and goal geometry. The robot was visually parallel to its starting direction in all ten runs; heading was not independently measured numerically.

For method m in run i, signed errors were ex = x̂m − x_tape and ey = ŷm − y_tape. The Euclidean endpoint error was di,m = √(ex² + ey²). Mean endpoint error is the average of di,m across ten runs. Endpoint RMSE is √[mean(di,m²)]. Both compare the final logged estimate at GOAL_REACHED with the later tape reading.

## Per-run endpoints

All positions are in metres. Endpoint errors and one-sigma uncertainties are in centimetres. Odom is raw odometry relative to the marked start; EKF is the camera-bearing-corrected estimate. The tape readings are shown to four decimal places to preserve the recorded values; this format does not imply tape accuracy to 0.1 mm.

| Run | Tape x | Tape y | Odom x | Odom y | EKF x | EKF y | Odom error cm | EKF error cm | σx cm | σy cm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| run01 | 2.0070 | 0.7024 | 2.002 | 0.608 | 1.981 | 0.705 | 9.42 | 2.64 | 5.40 | 2.00 |
| run02 | 2.0070 | 0.7024 | 2.012 | 0.582 | 1.985 | 0.708 | 12.07 | 2.22 | 5.46 | 1.98 |
| run03 | 2.0150 | 0.7100 | 1.986 | 0.653 | 1.984 | 0.712 | 6.41 | 3.07 | 5.45 | 1.98 |
| run04 | 2.0075 | 0.7060 | 1.963 | 0.726 | 1.983 | 0.706 | 4.84 | 2.42 | 5.48 | 1.98 |
| run05 | 2.0050 | 0.7070 | 1.965 | 0.714 | 1.982 | 0.706 | 4.01 | 2.30 | 5.44 | 1.96 |
| run06 | 2.0080 | 0.7039 | 1.976 | 0.678 | 1.982 | 0.707 | 4.10 | 2.57 | 5.52 | 2.03 |
| run07 | 2.0100 | 0.7080 | 2.009 | 0.569 | 1.991 | 0.716 | 13.89 | 2.05 | 5.41 | 1.98 |
| run08 | 2.0080 | 0.7050 | 2.023 | 0.485 | 1.993 | 0.721 | 22.02 | 2.19 | 5.42 | 1.97 |
| run09 | 2.0080 | 0.7060 | 1.982 | 0.672 | 1.983 | 0.709 | 4.30 | 2.47 | 5.49 | 1.97 |
| run10 | 2.0020 | 0.7050 | 2.019 | 0.515 | 1.986 | 0.714 | 19.03 | 1.78 | 5.38 | 1.96 |

## Summary of endpoint accuracy

| Measure | Odometry only | Camera bearing EKF |
|---|---:|---:|
| Mean Euclidean endpoint error | 10.01 cm | 2.37 cm |
| Euclidean endpoint RMSE | 11.79 cm | 2.39 cm |
| Worst Euclidean endpoint error | 22.02 cm | 3.07 cm |
| Signed x bias, estimate minus tape | -1.40 cm | -2.26 cm |
| Signed y bias, estimate minus tape | -8.53 cm | +0.48 cm |
| y coordinate RMSE | 11.51 cm | 0.66 cm |

The EKF had a smaller nominal endpoint error in 10 of 10 runs. Mean Euclidean endpoint error fell by 76.3% relative to odometry. The improvement was mainly lateral: raw odometry ended too far to the right on average (signed y bias -8.53 cm), whereas the EKF mean y bias was +0.48 cm. The EKF retained an x bias of -2.26 cm, so the camera correction did not remove every systematic error.

## Stopping performance and camera availability

All ten runs reported GOAL_REACHED with no sensor-loss pause rows. Active motion time averaged 26.73 s (range 26.40–27.10 s). The filter accepted an average of 112.6 T3 bearings per run (range 106–117). The hand-measured front gap averaged 19.73 cm (range 19.0–20.3 cm). Final ToF averaged 0.228 m (range 0.219–0.237 m), above the 0.19 m emergency threshold. These values support that the normal goal test, rather than the emergency threshold, ended the counted runs.

## Uncertainty and consistency check

At each stop, the coordinate-wise one-sigma values were σx = √Pxx and σy = √Pyy. Their ten-run mean values were 5.45 cm and 1.98 cm. Relative to the approximate tape endpoint, 10/10 absolute x differences were at most σx, and 10/10 absolute y differences were at most σy. This check did not use the off-diagonal covariance, and no numeric tape uncertainty was measured. The 100% coordinate coverage in this small dataset is compatible with conservative uncertainty; it does not prove that the covariance is statistically calibrated or that intermediate poses are accurate.

## Report figures

- **Figure 7.1:** `phase4_trajectories.png`. Ten odometry-only and EKF curves against the planned path, with approximate tape endpoints. These are estimated trajectories; the tape gives final points only.
- **Figure 7.2:** `phase4_endpoint_errors.png`. Paired endpoint Euclidean errors for all ten runs; dotted lines show mean errors.
- **Figure 7.3:** `phase4_endpoint_uncertainty.png`. Absolute final x and y errors versus the reported one-sigma coordinate values.
- **Figure 7.4:** `phase4_uncertainty_over_time.png`. Mean one-sigma position uncertainty during the curved motion; shading shows the minimum-to-maximum range across ten runs.
- **Figure 7.5 (supplementary):** `phase4_reference_deviation.png`. Distance of each *estimate* from the planned curve over active time. This is tracking deviation, not physical estimation error.

## Code and evidence to show the instructor

| Process | File and exact lines | What to show |
|---|---|---|
| Goal and measured geometry | `code/experiment_config.py:16–29`, `code/record_endpoint.py:56–66` | Fixed T3 and goal coordinates; tape-to-floor conversion. |
| Smooth curved reference | `code/curved_reference.py:10–32` | Cubic progress, lateral curve, heading, speed, turn rate. |
| Odometry inputs | `code/phase4_pilot.py:126–159` | Consecutive odometry pose differences converted to body-frame motion. |
| Motion prediction | `code/motion_model.py:12–49`, `code/bearing_ekf.py:30–34` | Euler state prediction, F and G, P propagation. |
| T3 measurement and EKF correction | `code/phase4_pilot.py:161–183`, `code/bearing_ekf.py:37–83` | 720p tag detection, bearing model and H, wrapped innovation, gain, Joseph update. |
| Goal control and safety | `code/path_controller.py:23–70`, `code/safety_logic.py:14–29`, `code/phase4_pilot.py:273–299` | Estimated-pose goal, bounded speed, tag/odom/ToF pauses, independent ToF abort and zero command. |
| Trial CSV | `code/phase4_pilot.py:310–335`, `code/record_endpoint.py:27–73` | Both estimates, covariance, sensor updates, stop reason, and separate hand measurement. |

Suggested screenshots are the T3 detection at 720p, a normal GOAL_REACHED terminal line, one start/goal layout photograph, and a tape photograph showing how the front goal offset was measured. Place the plotted PNGs beside the relevant result paragraphs. If a tape photograph was not taken for every run, do not imply that one was.

## Limits of the claim

The tape readings were made by hand relative to marked floor points; their resolution and placement uncertainty were not quantified. The shared tag and floor geometry can contribute systematic error to all ten tape coordinates. The logged final estimate is from the instant the stop was commanded, while the tape measurement was taken after the robot settled. Heading was judged visually. These limits do not change the observed comparison, but mean the reported centimetre values are approximate. Without continuous external position data, neither full-path estimation error nor covariance consistency along the entire trajectory was measured.
