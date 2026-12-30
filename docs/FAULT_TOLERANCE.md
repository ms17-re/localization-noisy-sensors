# Fault-tolerant localization: design and experiment contract

This extension reuses the original `localization` motion model, Jacobians,
simulator, and EKF. The original estimator files and original benchmark results
remain unchanged. New behavior lives in `fault_localization/`; ROS packaging is
under `ros2_ws/`. The earlier project is documented in [the legacy README](LEGACY_README.md).

## Data boundary and architecture

```text
experiment config + seed --> existing simulator --> independent noise streams
                                 |                          |
                           truth.npz                   fault injector
                                 |                          |
                     offline evaluation only          inputs.jsonl
                                 |                          |
                                 |                  input-only rosbag2
                                 |                    /clock + sensors
                                 |                          |
                                 |                +---------+---------+
                                 |                |         |         |
                                 |              A: old    B: guarded  C: robot_
                                 |                EKF       EKF       localization
                                 |                |         |         |
                                 +----------> causal estimates + diagnostics
                                                    |
                                             metrics and dashboard
```

`online.json` is an allowlisted input containing geometry, an initial pose
estimate and covariance, noise assumptions, and the frozen fault-handling policy.
It contains no true pose, fault schedule, or seed. Fault schedules are read only
by the offline injector and evaluator. Neither ROS estimator subscribes to a
truth or fault-label topic. The input bag has only `/clock` and three sensor topics.

The independent position and heading observations use separate random streams.
The simulator derives them from its own truth, not from integrated encoder data.
This is a simulated external position source, not a GPS receiver implementation.

## What is observable?

| Information | What it constrains | What remains ambiguous |
|---|---|---|
| Wheel increments | Relative forward travel and heading change under a no-slip model | Global position/heading offsets, scale bias, and traction |
| Absolute heading | Orientation in the known world convention | Absolute x/y position; whether a persistent offset is sensor bias without other evidence |
| Absolute x/y | World position | Instantaneous heading when stationary |
| A sequence of positions during motion | Can constrain heading through motion and covariance coupling | Heading/slip/bias can remain hard to separate under poor excitation or model mismatch |

The three-state filter estimates pose, not sensor bias. The persistent-innovation
monitor signals disagreement; it does not identify the true physical cause.
During wheel slip, a correct heading or position observation may disagree with a
bad motion prediction. Quarantining that observation can make accuracy worse.

## Motion and EKF equations

For wheel increments `l, r` and wheel spacing `b`, define `s=(l+r)/2`,
`delta=(r-l)/b`, `u=delta/2`, `a=sin(u)/u` (limit 1 at zero), and
`phi=theta+u`. The constant-curvature pose prediction is:

```text
x_next = x + s*a*cos(phi)
y_next = y + s*a*sin(phi)
theta_next = wrap(theta + delta)

F = [[1, 0, -dy], [0, 1, dx], [0, 0, 1]]
P_pred = F P F^T + G M G^T + Q_extra
```

Here `dx, dy` are the predicted displacement, `G` is the analytic wheel-distance
Jacobian returned by `motion.py`, and `M` is the two-wheel covariance. Initial
covariance is `diag(initial_std^2)`. The original A omits `Q_extra`.

For an accepted observation, the correction is:

```text
v = z - H*mean_pred             # wrap v for heading
S = H P_pred H^T + R
K = P_pred H^T S^-1             # implemented using a linear solve
mean_new = mean_pred + K*v      # wrap the resulting heading
P_new = (I-KH) P_pred (I-KH)^T + K R K^T
```

Heading uses `H=[0,0,1]`; position uses `H=[[1,0,0],[0,1,0]]`.
Rejecting an observation leaves the predicted mean/covariance unchanged, except
for the explicitly documented uncertainty adjustment during degraded re-entry.

## Innovation tests

For innovation `v = z - h(mean)` and innovation covariance
`S = H P H^T + R`:

```text
NIS = v^T solve(S, v)
```

Under a correct locally Gaussian model, NIS approximately follows a chi-square
distribution with the number of independently observed measurement dimensions.
The default upper-tail significance is 1%:

| Observation | Dimensions | NIS upper threshold | Corresponding Mahalanobis distance |
|---|---:|---:|---:|
| Heading | 1 | 6.634897 | 2.575829 |
| Position x/y | 2 | 9.210340 | 3.034854 |

The custom filter compares squared NIS to the first threshold. The established
baseline takes Mahalanobis distance thresholds, so its settings use the square
roots. Wheel data is a motion input to A/B, not an independent pose measurement;
it is not subjected to a fictitious wheel-pose innovation test.

These thresholds do not guarantee a 1% false-alarm rate in this experiment.
Bias, slip, local linearization, correlated innovations, and rejection all break
parts of the nominal model. Report the observed rate instead.

For slower disagreement, the filter keeps 20 signed whitened innovations and
checks the largest component's absolute mean times the square root of the window
length against 2.5. This is a **heuristic persistent-disagreement monitor**, not a
calibrated statistical proof of bias. It differs from testing one large outlier.
Its behavior is measured on separate tuning and held-out scenarios.

## Sensor status and return to service

An isolated failing observation is rejected while the sensor remains monitored.
Three consecutive failures, or a persistent-disagreement alarm, quarantine the
sensor. Rejected observations still serve as probes; they are never silently
removed from health monitoring.

Three consecutive probes that pass the ordinary gate restore normal service.
After at least eight seconds of quarantine, three sufficiently consistent probes
can instead trigger `degraded_reacquisition`: the observed state variances are
increased by squared residuals and the observation covariance is multiplied by
25 for that update. Subsequent observations are gated normally.

This rule provides a return path when a recovered sensor is far from a drifted
estimate. Eight seconds is an earliest re-entry time, not a recovery guarantee:
the stability condition must also pass. Stable but biased observations can fool
this mechanism. It intentionally does not reset the pose to truth or consult the
fault end time. Long quarantine, false recovery, and failure to recover within
the run are reported rather than hidden.

Missing observations are detected from acquisition age: heading timeout 0.5 s,
position timeout 2.5 s. Arrival age is recorded separately for every packet.
The wheel timeout displayed by diagnostics is 0.5 s. The evaluated dropout cases
remove absolute observations while keeping wheels available. If wheels disappear,
the node reports increasing state age; it does not claim a fresh current-time pose.

## Uncertainty and numerical stability

Prediction uses the original exact arc and Jacobians. Wheel covariance is
propagated as `G M G^T`, with an additional conservative pose process term:

```text
Q_extra = diag(0.06^2, 0.06^2, 0.045^2) * dt
```

This lets uncertainty grow without absolute corrections. It is a model allowance,
not an estimate of actual wheel slip. The filter wraps angular innovations and
headings, uses Joseph-form covariance correction, symmetrizes covariance, rejects
nonfinite data and nonpositive sensor covariances, and checks positive
semidefiniteness. Tiny roundoff eigenvalues receive a numerical floor; substantial
negative eigenvalues raise an error instead of being silently clipped away.
The position process standard deviation is in m/sqrt(s); the heading process
standard deviation is in rad/sqrt(s).

## Timestamps, buffering, and replay

Packets contain acquisition time `stamp`, delivery time `arrival`, sensor type,
values, covariance, and wheel integration duration. JSONL and rosbag2 preserve
delivery order, including deliberate reordering. ROS header stamps preserve
acquisition time; bag storage timestamps represent delivery time.

B retains two seconds of acquisition-ordered events and filter checkpoints,
with a hard cap of 2,000 history events. A late packet within the retained window
restores the preceding checkpoint, inserts the packet, and replays subsequent
predictions, corrections, and health decisions. Older packets and duplicates are
rejected with explicit reasons. Replay does not revise previously published
trajectory samples used for online error scoring.

A preserves the original filter equations. Its wrapper explicitly rejects late
observations because the old estimator requires ordered measurements. B replays
them; C uses `smooth_lagged_data: true` and two seconds of history. These are
documented capabilities, not identical algorithms.

The sensor acquisition clock follows the existing simulator contract: absolute
sample stamps align with encoder ticks. Absolute samples received before their
wheel packet are buffered. Nonaligned acquisition stamps are rejected; arbitrary
asynchronous interpolation is outside this implementation. Delayed wheel packets
retain their own integration duration. The primary fault suite delays/reorders
absolute observations, not wheel intervals.
The automated ROS comparison fixes encoder/output frequency to 20 Hz; its node's
`wheel_dt` parameter is 0.05 s and must match the wheel recording.

A backward `/clock` jump clears the prior epoch's state, history, pending events,
and health trackers, restoring the configured initial prior. An old sensor packet
does **not** trigger a clock reset. Duplicate IDs are scoped to the clock epoch.
Packets stamped too far into the future are rejected.

## ROS 2 input/output contract

The verified environment is ROS 2 Jazzy on Ubuntu 24.04 in WSL, matching the
distribution used by the warehouse environment. The installed baseline is
`robot_localization` 3.8.4. No warehouse files or configuration are changed.

| Topic | Message | Fused information and convention |
|---|---|---|
| `/sensors/wheel` | `nav_msgs/msg/Odometry` | Body-frame forward speed and yaw rate from one encoder pair; pose fields are unused |
| `/sensors/heading` | `sensor_msgs/msg/Imu` | Absolute yaw only, represented by a unit quaternion; frame `base_link`, world orientation convention `map`/ENU |
| `/sensors/position` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Independent x/y in `map`; no orientation information fused |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulated delivery clock; the recording adds a 1 s offset to avoid ROS's uninitialized zero time |
| `/estimates/original` | `nav_msgs/msg/Odometry` | A pose and covariance in `map`, child `base_link` |
| `/estimates/guarded` | `nav_msgs/msg/Odometry` | B pose and covariance in `map`, child `base_link` |
| `/estimates/robot_localization` | `nav_msgs/msg/Odometry` | C output, remapped from `odometry/filtered` |
| `/diagnostics/original`, `/diagnostics/guarded` | `diagnostic_msgs/msg/DiagnosticArray` | Decision reason, acceptance, pre-gate NIS, rolling statistic, packet age, replay count, epoch, sensor status, state age, uncertainty, and callback processing time |

Units are metres, seconds, radians, m/s, and rad/s. Pose/twist covariance uses
ROS row-major 6-by-6 ordering `(x, y, z, roll, pitch, yaw)` and the corresponding
velocity order. The planar covariance occupies indices `[0, 1, 5]`, including
cross terms. IMU covariance is row-major 3-by-3; unused angular velocity and
acceleration have covariance element 0 set to -1. A/B do not estimate velocity,
so their output twist covariance advertises large uncertainty.

Wheel increments are converted once to `(vx, wz)`, preserving their off-diagonal
covariance. C fuses those velocities and a `vy=0` nonholonomic model constraint.
A/B already impose that no-lateral-motion constraint in their kinematics. No
estimator fuses encoder-derived pose as additional independent evidence, and no
encoder-derived yaw rate is republished as independent IMU data.

All simulated sensors are collocated with `base_link`; no sensor extrinsic TF
is required. The comparison publishes no competing TF transforms. `map` is a
fixed Cartesian observation frame; global pose corrections may jump. This is
not a drop-in navigation TF tree or an implementation of geographic coordinates.

## Evaluation definitions

All position and heading scores include the known initial pose. Heading error
is wrapped. Standalone outputs are sampled at the delivery clock. ROS outputs
are indexed by simulated **receipt time**, not backdated output header stamps,
so late corrections cannot improve an earlier online estimate retrospectively.

| Metric | Definition |
|---|---|
| Position RMSE | `sqrt(mean(dx^2 + dy^2))` |
| Heading RMSE | `sqrt(mean(wrap(dtheta)^2))`, also reported in degrees |
| False-alarm rate | Rejected healthy absolute observations / delivered healthy absolute observations; healthy means no injected fault affects that sensor at its acquisition time. After-effects can therefore count as false alarms. Buffered waiting notifications are excluded. |
| Rejection rate | Rejected delivered absolute observations / all delivered absolute observations; wheel prediction packets are excluded |
| Detection delay | First corresponding rejection/monitor alarm delivery time minus fault start; dropout/delay can also alarm through the age timeout. For slip, only system disagreement in another observation is measurable, not reliable wheel-fault attribution. No alarm is `null`. |
| Sensor return | Delivery time of the third consecutive accepted observation acquired after the fault ends, minus fault end. For a wheel fault there is no equivalent absolute-sensor return score. |
| Pose recovery | Time after fault end until position error stays below 0.5 m and heading error below 10 degrees for 2 s. `null` means not recovered within the observation horizon, not zero seconds. |
| NIS | Pre-gate statistic for all eligible observed samples, including rejected ones; also mean NIS/dimension and fraction below the nominal 99% upper threshold |
| NEES | `error^T solve(P, error)` on the planar pose, with wrapped heading; report mean and fraction below the nominal 95% upper threshold 7.814728 |
| A/B processing latency | Wall time around a complete `Engine.receive()` call, including replay/checkpoints; median and p95 |
| ROS sensor-to-output latency | Wall time from publication of the batch matching the output's header stamp to output receipt; includes timer, transport, and scheduling delays. It is not C's inner filter computation time. |

The unmodified C public API does not expose per-measurement NIS, acceptance,
rejection, or quarantine decisions. Its corresponding metrics and inner compute
latency are explicitly unavailable (`null`); zero would falsely suggest perfect
detection. NEES, pose recovery, RMSE, output count, and black-box output latency
are still measured. Debug-instrumented internal C metrics would require a
separate experiment; none are claimed here.
ROS clock callback ordering can also cause a valid recorded packet to arrive
before the node observes its delivery-clock update. The strict future-time guard
can reject it; these timing rejections remain in the observed rates rather than
being removed from the evaluation.

NIS/NEES summaries are consistency diagnostics, not formal independent-sample
confidence tests. Time samples are correlated, initial errors are fixed rather
than random draws from the prior, and gating changes the innovation distribution.
Covariances from A/B and C also come from different process models.

## Tuning and comparison limits

Tuning uses seeds 0, 1, 2 on healthy and spike scenarios. Held-out evaluation uses
seeds 100, 101, 102 on ten scenarios. The policy was frozen after the six tuning
runs and before the 30 held-out runs; its SHA256 with LF-normalized line endings is
`23800dbf058a129cb453834bdd3aa8421bb3bde3e6d4b9a90ecd6b0356e32837`.
NIS quantiles are fixed statistical choices. Recovery and persistent-monitor
settings are engineering heuristics assessed on the tuning cases, not optimized
against held-out outcomes. Poor held-out outcomes remain in the report.

C is an established 15-state omnidirectional EKF with planar constraints. A/B are
three-state kinematic filters. The recorded observations, covariance information,
pose prior, and frame conventions are comparable; the motion models and timing
are not identical. The baseline's velocity process noise is a stated reasonable
configuration, not an exhaustive baseline tuning search. A general claim that B
outperforms established localization software would be unsupported.

## Verified official references

These were checked together with installed Jazzy interfaces and package versions:

- [Jazzy Odometry message](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/nav_msgs/msg/Odometry.msg)
- [Jazzy IMU message and covariance conventions](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/sensor_msgs/msg/Imu.msg)
- [robot_localization parameter reference](https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ros2/doc/state_estimation_nodes.rst)
- [robot_localization 3.8.4 Mahalanobis implementation](https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/3.8.4/src/filter_base.cpp)
- [Official ROS 2 Python subscriber pattern](https://raw.githubusercontent.com/ros2/examples/jazzy/rclpy/topics/minimal_subscriber/examples_rclpy_minimal_subscriber/subscriber_member_function.py)
- [Official Jazzy rosbag2 Python writer/reader API test](https://raw.githubusercontent.com/ros2/rosbag2/jazzy/rosbag2_py/test/test_sequential_writer.py)
- [NIST chi-square critical values](https://www.itl.nist.gov/div898/handbook/eda/section3/eda3674.htm)

ROS documentation HTML pages were protected by an anti-bot page during this
session. Official source references and installed `ros2 interface show` output
were used to verify the actual APIs rather than relying on an unverified tutorial.
