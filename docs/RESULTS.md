# Executed results

These results were produced in this workspace by executing the six supplied
configurations with seeds 0–9: **60 simulations and paired odometry/EKF
evaluations**. No measurements below are forecasts. The environment was Python
3.11.7, NumPy 2.4.6, Matplotlib 3.11.2, Pillow 13.0.0, and pytest 9.2.0 on Windows,
using the local CPU. See `requirements-lock.txt` for all installed dependencies.

The table reports mean ± sample standard deviation of per-run RMSE. Durations
are 20 seconds for straight travel and 40 seconds for all other configurations.
The position metric is Euclidean RMSE; heading differences are wrapped before
computing RMSE. The initial pose at time zero is included.

| Experiment | Method | Position RMSE [m] | Heading RMSE [deg] |
|---|---|---:|---:|
| straight | odometry | 1.829 ± 0.296 | 23.304 ± 2.898 |
| straight | EKF | 0.063 ± 0.010 | 1.563 ± 0.141 |
| turns | odometry | 2.745 ± 0.250 | 47.877 ± 3.968 |
| turns | EKF | 0.063 ± 0.013 | 1.565 ± 0.141 |
| closed | odometry | 4.067 ± 0.382 | 47.674 ± 3.969 |
| closed | EKF | 0.063 ± 0.015 | 1.559 ± 0.140 |
| slip | odometry | 8.157 ± 0.234 | 119.461 ± 2.961 |
| slip | EKF | 0.279 ± 0.026 | 4.354 ± 0.154 |
| dropout | odometry | 8.157 ± 0.234 | 119.461 ± 2.961 |
| dropout | EKF | 4.803 ± 0.100 | 82.168 ± 1.845 |
| biased absolute sensors | odometry | 0.441 ± 0.185 | 4.499 ± 1.842 |
| biased absolute sensors | EKF | 2.623 ± 0.034 | 25.740 ± 0.212 |

The full-precision [summary](benchmark_summary.csv) also includes heading RMSE in
radians and min/max values. The [per-seed table](benchmark_per_seed.csv) preserves
individual outcomes. Raw recordings, resolved configs, state/covariance arrays,
and per-run metrics are in `outputs/benchmark/`. Selected seed-0 figures below
illustrate behavior; the table uses every seed, rather than selecting the best
figure's result.

## What worked

Under nominal conditions, unequal encoder scale errors gradually corrupt
orientation. Even a small heading error bends a straight path; integrating it
for many seconds produces metres of position drift. Frequent heading corrections
remove much of that error, while occasional position fixes anchor x/y.

![Closed-path comparison, seed 0](figures/closed.png)

The ground-truth circle closes to numerical tolerance. Odometry does not, while
the EKF stays close to the truth. The error bands show what the filter predicts
its uncertainty to be. The 10-seed results support the same qualitative
conclusion across straight, turning, and closed trajectories for these settings.

The slip experiment reduces the left wheel's ground travel by 35% and the right
wheel's by 10% between 10 and 18 seconds. Encoders still report rotation. The EKF
receives no slip notification; absolute measurements help it remain much closer
than odometry, but RMSE increases relative to nominal operation.

## Failure 1: losing observations during slip

The dropout experiment uses exactly the same slip configuration and random seed
as its paired slip run, but omits both absolute sensors during `[12, 28)` seconds.
It retains wheel packets. This is why odometry has identical metrics in the slip
and dropout rows.

![Slip with sensor dropout, seed 0](figures/dropout.png)

The EKF has no observation that can distinguish spinning wheels from real motion
during the outage. Position and heading errors become very large. Its assumed
wheel noise is independent and zero mean, while the simulated slip and encoder
bias are systematic. Covariance grows, but substantially understates the actual
error in this figure. Heading error also becomes large enough that a local
linear approximation is unreliable.

At 28 seconds, new heading and position packets cause an abrupt correction.
Heading recovers quickly, while position takes several fixes and retains a
visible error at the end. The filter's propagated covariance and cross-state
correlations were calculated around a badly wrong trajectory; small stated
covariance does not justify treating the recovered position as accurate. The
plot demonstrates failure and partial recovery; it does not prove that any one
noise-tuning change would fix the problem.

## Failure 2: confidently trusting biased sensors

This diagnostic deliberately removes encoder scale bias and introduces a
constant absolute-position offset `[2, -1.5]` m and heading offset `0.45` rad
(about 25.8 degrees). Encoder random noise remains. Both methods still use the
same recording within every run. These conditions differ from the nominal
scenario, so comparisons between scenario rows are descriptive rather than a
single-parameter filter benchmark.

![Biased absolute measurements, seed 0](figures/biased_absolute.png)

The EKF assumes its absolute sensors have zero-mean random errors. A fixed offset
does not average away, so repeated updates push the state toward a wrong pose.
Its heading error remains close to the injected heading bias, and its position
error greatly exceeds its predicted bands. Odometry is better here because its
wheel scale calibration is correct and it never uses the biased observations.

This is a useful engineering result: extra sensors help only when their models
are credible. Calibration, explicit bias states, innovation analysis, and robust
sensor handling are possible next experiments. They have **not** been implemented
or evaluated as fixes in this starter project.

## Animation

The full closed-path seed-0 replay was rendered with stride 10 and 20 fps:

![Closed-path animated replay](figures/closed.gif)

It contains 201 frames (including the final timestamp) and plays at 4× simulated
real time. The line attached to the EKF marker indicates heading, and the ellipse
shows predicted 95% joint position uncertainty.

## Validation performed

- Motion/simulator milestone: **21 tests passed**.
- EKF milestone: **8 additional tests passed**.
- Complete suite, including truth-independent replay, PNG/GIF artifacts, and
  CLI validation: **32 tests passed**.
- Executed `simulate`, `replay`, and `evaluate` for a first straight-path run.
- Executed all 60 benchmark runs and generated seed-0 plots for all six scenarios.
- Executed full-length closed-path GIF generation; inspected nominal, dropout,
  and biased-sensor plots.

Reproduce with a fresh destination:

```powershell
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m localization suite --configs configs/straight.json configs/turns.json configs/closed.json configs/slip.json configs/dropout.json configs/biased_absolute.json --seeds 10 --out outputs/reproduced_benchmark
.\.venv\Scripts\python.exe -m localization animate --run outputs/reproduced_benchmark/closed/seed_000 --stride 10 --fps 20
```

These are synthetic results under fixed parameters and ten sensor-noise seeds.
No hardware validation, broad parameter search, held-out tuning study, empirical
confidence-coverage study, or performance timing benchmark is claimed.
