# Fault-tolerant localization: executed results

The held-out benchmark contains **30 recordings**, each replayed through three ROS estimators.
Ten scenarios use seeds 100, 101, and 102, with 20-second trajectories and a 20 Hz encoder clock.
Six separate tuning simulations used seeds 0, 1, and 2. The frozen policy was not adjusted to improve held-out outcomes.

A is the original EKF wrapped as a ROS node; B is the guarded node; C is installed `robot_localization` 3.8.4.
The tables below use **ROS receipt-time trajectories for all three**, not smoothed historical poses.
Standalone A/B metrics are preserved separately in the downloadable data.

Values are mean +/- sample standard deviation of per-run RMSE across three seeds.

## Position accuracy

| Scenario | A [m] | B [m] | C [m] |
|---|---:|---:|---:|
| combined | 0.633 +/- 0.020 | 1.318 +/- 0.829 | 0.378 +/- 0.020 |
| delayed_position | 0.069 +/- 0.030 | 0.110 +/- 0.012 | 0.121 +/- 0.012 |
| encoder_slip | 0.171 +/- 0.009 | 1.476 +/- 0.376 | 0.682 +/- 0.935 |
| heading_bias | 1.208 +/- 0.016 | 0.117 +/- 0.012 | 0.117 +/- 0.014 |
| heading_drift | 0.596 +/- 0.012 | 1.011 +/- 0.030 | 0.804 +/- 0.081 |
| healthy | 0.055 +/- 0.022 | 0.110 +/- 0.014 | 0.112 +/- 0.017 |
| isolated_outlier | 0.153 +/- 0.012 | 0.110 +/- 0.019 | 0.114 +/- 0.019 |
| out_of_order_heading | 0.057 +/- 0.025 | 0.110 +/- 0.013 | 0.113 +/- 0.018 |
| sensor_dropout | 0.075 +/- 0.027 | 0.116 +/- 0.019 | 0.117 +/- 0.028 |
| sustained_outliers | 1.082 +/- 0.014 | 0.120 +/- 0.007 | 0.122 +/- 0.007 |

## Heading accuracy

| Scenario | A [deg] | B [deg] | C [deg] |
|---|---:|---:|---:|
| combined | 18.736 +/- 0.136 | 21.447 +/- 9.569 | 10.944 +/- 1.099 |
| delayed_position | 1.295 +/- 0.109 | 1.450 +/- 0.095 | 1.735 +/- 0.146 |
| encoder_slip | 3.363 +/- 0.157 | 29.282 +/- 7.607 | 15.438 +/- 19.905 |
| heading_bias | 26.200 +/- 0.162 | 2.223 +/- 0.552 | 2.377 +/- 0.290 |
| heading_drift | 13.322 +/- 0.169 | 22.970 +/- 0.584 | 22.133 +/- 1.046 |
| healthy | 1.295 +/- 0.109 | 1.458 +/- 0.081 | 1.736 +/- 0.143 |
| isolated_outlier | 1.296 +/- 0.108 | 1.458 +/- 0.082 | 1.735 +/- 0.145 |
| out_of_order_heading | 1.376 +/- 0.115 | 1.504 +/- 0.108 | 1.825 +/- 0.128 |
| sensor_dropout | 1.578 +/- 0.279 | 1.665 +/- 0.282 | 1.915 +/- 0.327 |
| sustained_outliers | 1.293 +/- 0.105 | 1.459 +/- 0.083 | 1.735 +/- 0.144 |

## Acceptance and consistency

B statistics below include pre-gate innovations, including rejected observations. They do not use only the accepted subset.
False alarms count rejected healthy absolute samples / delivered healthy absolute samples; post-fault contamination can therefore cause false alarms.

| Scenario | B false alarms [%] | B rejected [%] | B mean NIS/dimension | B mean NEES | B fraction NEES <= 7.815 |
|---|---:|---:|---:|---:|---:|
| combined | 23.78 | 36.93 | 26.053 | 24.388 | 0.423 |
| delayed_position | 0.60 | 0.56 | 0.889 | 1.625 | 0.997 |
| encoder_slip | 41.25 | 41.25 | 12.722 | 40.861 | 0.365 |
| heading_bias | 1.37 | 30.14 | 15.049 | 1.606 | 0.993 |
| heading_drift | 51.56 | 35.00 | 8.480 | 87.078 | 0.326 |
| healthy | 0.42 | 0.42 | 0.887 | 1.712 | 0.997 |
| isolated_outlier | 1.67 | 2.08 | 1.574 | 1.673 | 0.997 |
| out_of_order_heading | 0.21 | 0.42 | 0.884 | 1.687 | 0.997 |
| sensor_dropout | 0.21 | 0.21 | 0.876 | 1.361 | 0.998 |
| sustained_outliers | 1.29 | 4.58 | 5.846 | 1.709 | 0.994 |

The nominal mean NEES reference is 3 for a calibrated three-dimensional Gaussian pose error.
These are diagnostic references, not independent-sample confidence tests; time correlation, fixed initial error, gating, and model mismatch matter.
A/C NEES and NIS where exposed, along with all individual outcomes, are in [the full metrics](fault_per_run.csv).

## Detection and recovery

The table reports B. Counts are detected/observed fault episodes or recovered/observed episodes.
Times are conditional medians **only among episodes with a result**; missing episodes are retained in the counts, not treated as zero.
Pose recovery requires error below 0.5 m and 10 degrees for a full two seconds after fault end.
Sensor return requires three consecutive accepted post-fault observations. Slip alarms indicate system disagreement, not reliable wheel-fault isolation.

| Scenario / fault / sensor | Alarms | Delay [s] | Sensor returns | Return [s] | Pose recoveries | Recovery [s] |
|---|---:|---:|---:|---:|---:|---:|
| combined / bias / heading | 3/3 | 0.00 | 3/3 | 2.10 | 1/3 | 1.50 |
| combined / dropout / position | 3/3 | 2.05 | 1/3 | 3.50 | 1/3 | 2.50 |
| combined / slip / wheel | 3/3 | 0.75 | n/a | n/a | 1/3 | 4.50 |
| delayed_position / delay / position | 0/3 | n/a | 3/3 | 1.00 | 3/3 | 0.00 |
| encoder_slip / slip / wheel | 3/3 | 0.90 | n/a | n/a | 0/3 | n/a |
| heading_bias / bias / heading | 3/3 | 0.00 | 3/3 | 0.40 | 3/3 | 0.00 |
| heading_drift / drift / heading | 3/3 | 3.40 | 0/3 | n/a | 0/3 | n/a |
| isolated_outlier / outlier / position | 3/3 | 0.00 | 3/3 | 1.49 | 3/3 | 0.04 |
| out_of_order_heading / reorder / heading | 2/3 | 4.70 | 3/3 | 0.20 | 3/3 | 0.00 |
| sensor_dropout / dropout / heading | 3/3 | 0.45 | 3/3 | 0.20 | 3/3 | 0.00 |
| sensor_dropout / dropout / position | 3/3 | 2.05 | 3/3 | 1.00 | 3/3 | 0.00 |
| sustained_outliers / outlier / position | 3/3 | 0.00 | 3/3 | 2.00 | 3/3 | 0.00 |

A/B/C per-episode recovery values are preserved in [fault metrics](fault_episodes.csv).
C does not expose per-observation NIS, accept/reject decisions, or sensor quarantine through its public API.
Its detection, sensor-return, rejection, and inner-computation metrics are unavailable (`null`), not perfect zeros.
C pose recovery, NEES, RMSE, and black-box latency are measured.

## Processing and ROS latency

Values below are means of the three per-run medians/p95s. They are measured on the documented WSL host during replay at requested 2x speed.
A/B receive time includes validation, covariance work, checkpoints, and any delayed replay. C inner compute time is not observable here.
Batch-to-output time includes timers, ROS transport, and scheduling; it must not be compared as if it were inner algorithm computation.

| Scenario | Method | Receive median [ms] | Receive p95 [ms] | Batch-to-output median [ms] | Batch-to-output p95 [ms] |
|---|---|---:|---:|---:|---:|
| healthy | A: original | 0.528 | 0.892 | 4.665 | 7.452 |
| healthy | B: guarded | 0.756 | 1.229 | 5.044 | 7.958 |
| healthy | C: established | n/a | n/a | 28.696 | 30.008 |
| delayed_position | A: original | 0.490 | 1.035 | 4.367 | 7.590 |
| delayed_position | B: guarded | 0.736 | 1.471 | 4.722 | 9.619 |
| delayed_position | C: established | n/a | n/a | 28.364 | 29.743 |

Actual wall playback durations and message counts are saved in each run's `ros_run.json`.
The machine was not an isolated real-time benchmarking host; ROS scheduling and host load contribute to variability.

The raw A/B ROS audits include 18 strict `future_stamp` rejections. Clock callback ordering can contribute to these even for valid recordings; eligible rejections remain in the reported rates.

## What the results demonstrate

- Abrupt heading bias and large position outliers are favorable cases for innovation rejection: B avoids many damaging corrections.
- Healthy operation pays a cost for conservative process uncertainty and rejection policies. B is not uniformly more accurate.
- Encoder slip is a motion-model fault. It can make healthy absolute observations look inconsistent, leading to harmful quarantine.
- Gradual drift can be assimilated before it becomes conspicuous; later rejection and re-entry can struggle to recover. Detecting disagreement is not identifying bias.
- Delay/reordering tests exercise causal bounded replay. A good wheel/heading combination can make discarding some delayed position data look competitive in these particular trajectories.
- Quarantine is not a permanent disabled flag: probes continue, but re-entry is not guaranteed before the 20-second horizon. A failed recovery remains a failed recovery.

Figures below use seed 100. The tables retain all three seeds, including failures not visible in a selected figure.

![Heading-bias comparison](figures/fault_heading_bias.png)

![Encoder-slip failure case](figures/fault_encoder_slip.png)

![Gradual-drift failure case](figures/fault_heading_drift.png)

## Reproduction and evidence

See [the design guide](FAULT_TOLERANCE.md) for equations, message/frame conventions, observability, thresholds, and exact metric definitions.
The README provides standalone and ROS commands. Full recordings and logs remain in `outputs/fault_held_out_20261229/`.
Compact committed evidence: [summary JSON](fault_summary.json), [per-run CSV](fault_per_run.csv), [fault episodes](fault_episodes.csv), and [environment](fault_environment.json).

Frozen policy SHA256 (LF-normalized UTF-8): `23800dbf058a129cb453834bdd3aa8421bb3bde3e6d4b9a90ecd6b0356e32837`.

No hardware validation, exhaustive baseline tuning, inner C latency measurement, safety certification, or general superiority claim is made.

## Separate longer recovery follow-up

A separate 40-second circle with seed 200 used the same heading-drift timing (5-14 s) and unchanged policy.
This is not another seed of the primary 20-second experiment: extending circle duration also changes its commanded angular speed.
It tests a practical return-to-service path over a longer horizon, not universal recovery or an unchanged-trajectory continuation.

| Method | Position RMSE [m] | Sensor return after fault [s] | Pose recovery after fault [s] |
|---|---:|---:|---:|
| A: original | 0.555 | 0.20 | 13.00 |
| B: guarded | 0.901 | 8.10 | 7.90 |
| C: established | 1.947 | n/a | n/a |

The guarded node returns the recovered heading stream to service in this follow-up, but its whole-run RMSE remains worse than A.
The follow-up is excluded from the three-seed primary tables. [Raw follow-up metrics](fault_recovery_followup.json).
