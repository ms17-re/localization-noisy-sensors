# Fault-Tolerant Robot Localization

A differential-drive localization experiment that studies what happens when
sensors become unreliable. It compares the original NumPy EKF, an EKF with
innovation monitoring and delayed-measurement replay, and ROS 2
`robot_localization` on the same recorded sensor information.

The focus is both **pose accuracy** and **trustworthy uncertainty**: rejecting
bad data can help, but rejecting a healthy sensor after a bad prediction can
also make localization worse.

![Three-estimator comparison during a heading fault](docs/figures/fault_heading_bias.gif)

The animation shows ground truth and causal estimates during an injected fault.
Shading marks the fault interval for offline interpretation; online estimators
never receive those labels.

## Estimation and fault handling

Pose is `[x, y, theta]`, in metres and radians. The robot predicts movement from
left/right encoder increments and corrects that prediction using independent
heading and absolute-position observations.

The guarded estimator adds:

- Normalized innovation squared (NIS) gates: does an observation disagree more
  than its predicted uncertainty allows?
- A rolling signed-innovation monitor for persistent disagreement, kept distinct
  from isolated-outlier rejection.
- Sensor quarantine, continued probes, and explicit recovery/degraded re-entry.
- A bounded two-second history for inserting delayed observations and replaying
  subsequent filter operations.
- Diagnostics for acceptance/rejection, age, sensor status, covariance, replay,
  processing latency, and clock epochs.

The original EKF equations remain unchanged in `localization/`. Ground truth and
fault schedules are used only by simulation and evaluation. Encoder-derived pose
and velocity are not fused as independent evidence.

**An estimate is an answer; covariance is predicted uncertainty; accuracy is
measured against truth.** Small covariance does not prove that an estimate is
correct. The failure experiments make that distinction visible.

See [architecture, equations, sensor observability, ROS messages, and metric definitions](docs/FAULT_TOLERANCE.md).

## Code map

| Location | Responsibility |
|---|---|
| `localization/` | Original motion model, simulator, EKF, replay, plots, and CLI |
| `fault_localization/events.py` | Acquisition/delivery timestamps and sensor-only packet recordings |
| `fault_localization/injector.py` | Bias, drift, slip, outliers, dropout, delay, and reordering |
| `fault_localization/filter.py` | NIS gates, persistent-disagreement monitoring, and recovery |
| `fault_localization/replay.py` | Bounded history, delayed replay, status, and clock resets |
| `fault_localization/evaluation.py` | Accuracy, detection, recovery, rejection, NIS/NEES, and timing metrics |
| `fault_localization/experiment.py` | Standalone runs and seeded experiment suites |
| `fault_localization/ros_io.py`, `ros_node.py` | ROS messages, frames, covariance conversion, and nodes |
| `fault_localization/bag.py`, `ros_benchmark.py` | Input-only rosbag2 and A/B/C ROS replay |
| `fault_localization/visualization.py` | Comparison dashboard and GIF |
| `configs/faults/` | Separate tuning/held-out scenarios and frozen online policy |
| `ros2_ws/src/fault_localization_ros/` | Reusable ROS package, launch file, and established-baseline configuration |
| `tests/` | Original tests plus gating, replay, recovery, clock, covariance, and ROS conversion checks |

## Run without ROS

Use Python 3.11 and run from the repository root. Skip environment creation if
an existing `.venv` works; use a fresh environment when changing Python versions.

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\python.exe -m pytest -q

.\.venv\Scripts\python.exe -m fault_localization.experiment run --experiment configs/faults/heading_bias.json --seed 100 --policy configs/faults/policy.json --out outputs/fault_demo
.\.venv\Scripts\python.exe -m fault_localization.experiment animate --run outputs/fault_demo
```

On Linux, replace the executable with `python3` or the Python inside your virtual
environment. ROS-specific tests skip automatically when ROS is unavailable.

Outputs include a sensor-only `inputs.jsonl`, separate `truth.npz`, online-only
settings, estimator histories, per-observation audits, metrics, and `dashboard.png`.
The animation command adds `comparison.gif`. Use a new output directory for each
simulation; derived plots can be regenerated.

## Run with ROS 2 Jazzy

The ROS path uses Ubuntu 24.04/Jazzy and its system Python 3.12. The Windows virtual
environment is for standalone runs, not ROS imports. Required ROS packages include
`rclpy`, `robot_localization`, `rosbag2_py`, the sqlite3 bag plugin, standard message
packages, and `launch_ros`. NumPy, Matplotlib, PyYAML, pytest, setuptools, and colcon
must be available in the same Linux environment.

From a Jazzy-enabled Linux or WSL terminal, in this repository:

```bash
bash scripts/build_ros.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install_standard/setup.bash
export ROS_LOG_DIR="$PWD/.ros/log"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"

python3 -m pytest -q
python3 -m fault_localization.experiment run --experiment configs/faults/heading_bias.json --seed 100 --policy configs/faults/policy.json --out outputs/ros_fault_demo
python3 -m fault_localization.ros_benchmark --run outputs/ros_fault_demo --rate 2
python3 -m fault_localization.experiment animate --run outputs/ros_fault_demo
```

The build script stages shared Python modules inside the ROS package, then runs a
normal colcon install into project-local directories. Rebuild after changing
Python source used by the installed nodes. The original source is maintained once.

The ROS runner creates an input-only bag, launches A/B/C, replays that bag with
its recorded delivery clock, and collects causal outputs. It isolates the
experiment using ROS domain 73 unless `ROS_DOMAIN_ID` is already set. It does not
launch a GUI or change another project's ROS configuration.

For manual playback instead of the automated runner, use two terminals:

```bash
# Terminal 1: source both setup files, then start the estimators.
python3 -m fault_localization.bag --run outputs/ros_fault_demo
ros2 launch fault_localization_ros comparison.launch.py online_config:="$PWD/outputs/ros_fault_demo/online.json"
```

```bash
# Terminal 2: source /opt/ros/jazzy/setup.bash and use the same ROS_DOMAIN_ID.
export ROS_DOMAIN_ID=73
ros2 bag play outputs/ros_fault_demo/input_bag --rate 1
```

The bag already contains `/clock`; do not add a second clock publisher. If the
automated runner already wrote `input_bag`, skip the bag-writing command.
Manual launch uses the packaged C defaults; the automated runner also saves its
resolved prior/process-noise configuration for repeatable comparison.

## Reproduce the experiment suite

Tuning and held-out evaluation use different scenarios and disjoint seeds.
The policy is frozen before held-out evaluation; poor outcomes are retained.

```bash
python3 -m fault_localization.experiment benchmark --manifest configs/faults/tuning.json --policy configs/faults/policy.json --out outputs/my_tuning
python3 -m fault_localization.experiment benchmark --manifest configs/faults/held_out.json --policy configs/faults/policy.json --out outputs/my_held_out
python3 -m fault_localization.ros_benchmark --root outputs/my_held_out --rate 2
```

Each held-out recording can be replayed repeatedly. The suite includes healthy
operation, heading bias and drift, encoder slip, isolated/sustained position
outliers, dropout, delay, reordering, and one combined-fault scenario. The summary
keeps standalone A/B and ROS A/B/C results separate.

See [measured results, recovery behavior, latency, and failure cases](docs/FAULT_RESULTS.md).
See [validation evidence and artifact checks](docs/FAULT_VALIDATION.md) for test
results, host details, and raw-recording reproducibility commands.
The unmodified `robot_localization` public API does not expose per-measurement
NIS or rejection decisions; those C metrics are marked unavailable, not zero.

## Assumptions and limitations

The estimator assumes planar motion, known wheel spacing, collocated sensors,
and absolute observations in a common world frame. Acquisition times follow the
encoder tick grid. It does not estimate sensor bias, model lateral skid, perform
global relocalization, or identify every fault's physical cause.

A/B use three-state kinematics; C uses a 15-state filter with planar constraints.
Timing and process models differ, so this is a documented comparison rather than
a claim of universal superiority. Conservative uncertainty can reduce healthy-run
accuracy, and gating can reject useful observations after model failure. Recovery
is measured with explicit thresholds and observation horizons.

The [original EKF guide](docs/LEGACY_README.md) and [original benchmark](docs/RESULTS.md)
remain available.
