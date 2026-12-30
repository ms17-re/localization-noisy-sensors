# Validation and reproducibility

## Baseline preserved

Before adding fault handling, the original 32 tests passed and twelve fresh
legacy runs completed: four original configurations with seeds 0, 1, and 2.
Their [baseline summary](fault_legacy_baseline.csv) is retained separately from
the earlier ten-seed benchmark. `localization/`, the original six configurations,
the earlier result tables, and the original demo assets were not modified.

The pre-extension README, including its existing local edits, is preserved in
`docs/LEGACY_README.md` with relative links adjusted for its new directory. An
exact pre-extension snapshot is also retained in the local baseline output folder.

## Checks executed

| Check | Observed result |
|---|---|
| Original Windows baseline | 32 tests passed |
| Extended standalone Windows suite | 51 passed; ROS-specific module skipped |
| Full Jazzy suite | 58 tests passed, including actual ROS message/bag APIs and buffered-observation diagnostics |
| Normal colcon package build | Successful in project-local `ros2_ws/install_standard` |
| Tuning runs | Six simulations, seeds 0-2 on two scenarios |
| Primary held-out recordings | Thirty simulations, seeds 100-102 on ten scenarios |
| Primary ROS comparison | All thirty recordings replayed through A/B/C |
| Input delivery | All 18,924 primary sensor packets reached each custom ROS node |
| Input bag isolation | Four topics only: clock, wheels, heading, position; no truth or fault annotations |
| Saved state/covariance checks | Finite values and positive-semidefinite planar covariance for all five saved methods per recording |
| Current-code replay check | All thirty standalone A/B pose/covariance histories reproduced within `1e-10` across Windows/WSL NumPy environments |
| Demo animation | 101 readable frames; heading-bias comparison includes all three ROS estimators |
| Longer recovery follow-up | Separate 40 s seed-200 run completed for A/B/C |
| Markdown and assets | Local links and code fences validated |

Fault-specific tests cover NIS gating, wrapped innovations, persistent
disagreement below the single-sample gate, quarantine and normal/degraded recovery,
delayed replay equivalence, bounded history, stale/duplicate/future timestamps,
clock resets, covariance growth, truth separation, acquisition-time fault labels,
full-duration recovery windows, ROS covariance cross terms, invalid frames, and
input-only rosbag2 with preserved delivery delays.

## Reproduce the checks

Standalone PowerShell:

```powershell
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe scripts/verify_fault_artifacts.py --root outputs/fault_held_out_20261229 --replay-check
```

Jazzy Linux/WSL, from the repository root:

```bash
bash scripts/build_ros.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install_standard/setup.bash
export ROS_DOMAIN_ID=73
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR="$PWD/.ros/log"
python3 -m pytest -q
```

The artifact checker expects the locally recorded benchmark to exist. A fresh
clone contains compact results and figures; regenerate raw recordings with the
README commands before auditing them, and pass the output directory you chose.
`--replay-check` reruns the current standalone kernels without overwriting any
stored result, comparing every saved causal pose and covariance within `1e-10`.

`.gitattributes` keeps shell scripts and configuration files in LF form during
Windows checkouts, so WSL scripts remain executable and the policy fingerprint
remains stable. The policy checksum additionally normalizes CRLF to LF.

## Limits of this validation

This is a synthetic software experiment on an Intel Core Ultra 7 165H host with
22 logical CPUs, Ubuntu 24.04 under WSL2, Jazzy, and `robot_localization` 3.8.4.
Exact library versions are in [environment evidence](fault_environment.json).
Windows standalone validation used Python 3.11.7; ROS used system Python 3.12.3.
ROS wall timing includes scheduling/host-load variability and is not a hard
real-time guarantee. Three held-out seeds do not establish broad statistical
generalization. The extended recovery run is a separate trajectory, not an
unchanged continuation of a primary run.

C's private innovation/rejection counters and inner processing latency were not
measured; public API limitations are explicitly recorded as unavailable. No
hardware or navigation-stack deployment is claimed.
