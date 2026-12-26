# Robot Localization with Noisy Sensors

A Python simulation of a differential-drive robot that compares wheel odometry
with an extended Kalman filter (EKF). The filter combines noisy wheel, heading,
and absolute-position measurements to estimate the robot's position and heading.

![Robot localization replay: ground truth, wheel odometry, and EKF](docs/figures/closed.gif)

The dark path is ground truth, orange is wheel odometry, and teal is the EKF
estimate. The short line indicates estimated heading; the ellipse shows predicted
95% position uncertainty. This recording plays at four times simulated real time.

## How localization works

The robot's pose is `[x, y, theta]`: position in metres and heading in radians.
Heading zero points along the positive x-axis; positive rotation is
counterclockwise. Angles are wrapped to `[-pi, pi)`.

Wheel odometry estimates pose by accumulating measured wheel travel. Small errors
in wheel calibration or heading can grow into substantial position drift. An EKF
uses additional observations to correct that drift while tracking uncertainty.

The simulator generates ground truth and sensor readings separately. Both
estimators process the same wheel recording and start from the same initial
estimate. Ground truth is loaded for evaluation and visualization, never for EKF
prediction or correction.

### Differential-drive motion

For left and right wheel increments `l` and `r`, with wheel spacing `b`:

```text
centre travel:   s = (l + r) / 2
heading change:  delta = (r - l) / b
```

Equal increments produce straight motion. A larger right increment turns the
robot left; equal and opposite increments rotate it in place. `motion.py`
integrates each step along an exact constant-curvature arc and returns analytic
Jacobians describing sensitivity to pose and wheel-distance errors.

### EKF prediction and correction

Each wheel packet predicts the next pose and propagates its covariance:

```text
mean_pred = motion(mean, wheel_distances)
P_pred = F P F^T + Q
```

A heading or position observation then corrects the prediction:

```text
innovation = measurement - predicted_measurement
S = H P_pred H^T + R
K = P_pred H^T S^-1
mean_new = mean_pred + K innovation
```

| Symbol | Meaning |
|---|---|
| `P` | Covariance of the pose estimate |
| `F` | Motion Jacobian with respect to pose |
| `Q` | Motion uncertainty, derived from wheel uncertainty through the wheel Jacobian `G` |
| `H` | Matrix selecting the state components directly observed by a sensor |
| `R` | Assumed measurement-noise covariance |
| `K` | Kalman gain, which balances the observation against the prediction |

Heading innovations are wrapped so that crossing the angle boundary does not
create a false full-turn error. The implementation solves a linear system for
`K` and uses the Joseph covariance update to improve numerical stability.

### Accuracy and uncertainty

The estimated pose is the filter's answer. Covariance describes its predicted
uncertainty under its assumptions. Accuracy is measured separately by comparing
the estimate with ground truth.

These can disagree: a filter can have small covariance while being far from the
true pose. Persistent sensor bias does not average away like independent
zero-mean noise. During sensor dropout, wheel drift continues without absolute
corrections. The supplied experiments expose both effects.

## Code structure

| File or directory | Role |
|---|---|
| `localization/motion.py` | Differential-drive geometry, angle wrapping, and Jacobians |
| `localization/simulator.py` | Trajectories, ground truth, noise, encoder bias, slip, and dropout |
| `localization/recording.py` | Timestamped sensor packets and JSONL recording validation |
| `localization/ekf.py` | Pose prediction, measurement correction, and covariance updates |
| `localization/replay.py` | Runs odometry and the EKF against one sensor recording |
| `localization/metrics.py` | Position RMSE and wrapped heading RMSE |
| `localization/plotting.py` | Trajectories, error plots, uncertainty ellipses, and GIFs |
| `localization/config.py` | Experiment defaults and JSON configuration validation |
| `localization/cli.py` | Simulation, replay, evaluation, animation, and benchmark commands |
| `configs/` | Straight, turning, closed-path, slip, dropout, and biased-sensor experiments |
| `tests/` | Geometry, Jacobian, angle, sensor, filter, and workflow checks |
| `docs/` | Recorded benchmark results, tables, and example figures |

Sensor packets contain only a timestamp, sensor type, and measured values. Wheel
packets hold incremental left/right distances. The encoder clock is the master
clock: heading and position rates must divide it, or be zero to disable that
sensor. At a shared timestamp, replay processes wheels, heading, then position.

## Setup

Use 64-bit Python 3.11 for the recorded dependency environment. Run these
PowerShell commands from the project directory. If `.venv` already works, skip
its creation. Use a fresh environment directory when changing Python versions.

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
```

On macOS/Linux, create the environment with `python3.11 -m venv .venv` and replace
`.\.venv\Scripts\python.exe` in the commands below with `.venv/bin/python`.

To install the dependency versions used for the saved benchmark:

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-lock.txt
.\.venv\Scripts\python.exe -m pip install --no-deps -e .
```

NumPy handles array algebra, Matplotlib draws the figures, Pillow writes GIFs,
and pytest runs the tests. Experiments run locally on a CPU.

## Run a simulation

Generate a recording, compare the estimators, and create an animation:

```powershell
.\.venv\Scripts\python.exe -m localization simulate --config configs/closed.json --seed 0 --out outputs/demo
.\.venv\Scripts\python.exe -m localization evaluate --run outputs/demo
.\.venv\Scripts\python.exe -m localization animate --run outputs/demo --stride 10 --fps 20
```

Use a new or empty destination for `simulate`; it refuses to overwrite existing
recordings. Evaluation and animation can be repeated in an existing run folder.

The run folder contains:

| Output | Contents |
|---|---|
| `config.json`, `run.json` | Resolved settings, random seed, and environment metadata |
| `sensors.jsonl` | Recorded estimator inputs |
| `truth.npz` | Actual poses and timestamps |
| `estimates.npz` | Odometry, EKF estimates, and covariance histories |
| `metrics.json` | Position and heading RMSE for both estimators |
| `trajectory.png` | Trajectories, errors, and predicted uncertainty |
| `animation.gif` | Animated replay |

To replay only the sensor recording, without loading ground truth:

```powershell
.\.venv\Scripts\python.exe -m localization replay --run outputs/demo
```

## Compare experiments

JSON files in `configs/` override the defaults in `localization/config.py`.
Sensor settings describe the simulated noise and bias; filter settings describe
what the EKF assumes. Keeping them separate allows deliberate model mismatch.

Run all six scenarios over seeds 0 through 9:

```powershell
.\.venv\Scripts\python.exe -m localization suite --configs configs/straight.json configs/turns.json configs/closed.json configs/slip.json configs/dropout.json configs/biased_absolute.json --seeds 10 --out outputs/benchmark_run
```

The suite writes per-seed metrics and summaries with means, sample standard
deviations, and min/max values. It generates a plot for seed 0 of each scenario.
Position RMSE measures Euclidean position error; heading RMSE uses wrapped angle
error. Both are evaluated at matching timestamps.

See [benchmark results and failure analysis](docs/RESULTS.md) for the saved
experiments, including a case where biased absolute sensors make the EKF worse
than wheel odometry.

## Tests and assumptions

```powershell
.\.venv\Scripts\python.exe -m pytest -q
```

Tests check motion geometry, analytic Jacobians against finite differences,
angle boundaries, sensor recordings, covariance behavior, truth-independent
replay, and plot/animation generation.

The model assumes planar motion, known wheel spacing, synchronized observations,
and a sufficiently good initial estimate. Slip reduces longitudinal ground travel;
lateral skid and vehicle dynamics are not modeled. The three-state EKF does not
estimate sensor biases or compensate for delayed measurements. Its covariance
can therefore understate actual error when these assumptions fail.
