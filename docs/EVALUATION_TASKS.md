# Your review tasks

Work through these in order. Record your answers and screenshots in a new
`docs/MY_REVIEW.md`. The expected observations are a guide to investigating the
implementation; they are not a substitute for running it yourself.

## 1. Reproduce a complete run

From the project folder:

```powershell
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m localization simulate --config configs/closed.json --seed 42 --out outputs/review_closed
.\.venv\Scripts\python.exe -m localization evaluate --run outputs/review_closed
.\.venv\Scripts\python.exe -m localization animate --run outputs/review_closed --stride 10 --fps 20
```

**Evidence:** test output, `metrics.json`, `trajectory.png`, and a playable GIF.
The delivered version has 32 passing tests. Explain what one meaningful test
protects against. If you rerun simulation, choose a fresh output folder.

## 2. Audit the truth boundary

Open five lines of `sensors.jsonl`. Identify units and the meaning of each value.
Find `replay()` and list all its inputs. Then temporarily hide truth:

```powershell
Move-Item -LiteralPath outputs/review_closed/truth.npz -Destination outputs/review_closed/truth.hidden.npz
.\.venv\Scripts\python.exe -m localization replay --run outputs/review_closed
Move-Item -LiteralPath outputs/review_closed/truth.hidden.npz -Destination outputs/review_closed/truth.npz
```

**Pass condition:** replay succeeds without truth. Explain why the known initial
estimate is allowed, while repeatedly looking up the current true heading would
invalidate the experiment. Identify the automated test that checks this boundary.

## 3. Check the geometry by hand

With wheel spacing 0.4 m and start `[0, 0, 0]`, predict the pose after:

1. Wheel increments `[1, 1]` m.
2. Wheel increments `[-0.1, 0.1]` m.
3. Wheel increments `[0.1, 0.2]` m.

**Pass condition:** explain why the first is straight, the second rotates in
place, and the third turns counterclockwise. Expected first two poses are
`[1, 0, 0]` and `[0, 0, 0.5]`. For the third, compute the circular-arc displacement
from the README equations and compare with `motion()` to within `1e-8`.

Explain why the wheel Jacobian is 3-by-2, the state Jacobian is 3-by-3, and neither
is a measurement covariance. Run the finite-difference Jacobian tests separately:

```powershell
.\.venv\Scripts\python.exe -m pytest tests/test_motion.py -q
```

## 4. Explain angles and uncertainty

Compute the wrapped difference between a prediction of +179 degrees and a
measurement of -179 degrees. Explain the sign and why a raw subtraction fails.

In `trajectory.png`, find one measurement correction and one interval between
position corrections. Explain the step in error and the changing uncertainty.
Describe the difference between a joint 95% position ellipse and a marginal
±1.96-standard-deviation band.

**Pass condition:** correctly explain a +2-degree innovation and why small
covariance alone does not establish accuracy.

## 5. Run the paired multi-seed experiments

```powershell
.\.venv\Scripts\python.exe -m localization suite --configs configs/straight.json configs/turns.json configs/closed.json configs/slip.json configs/dropout.json configs/biased_absolute.json --seeds 10 --out outputs/review_benchmark
```

**Evidence:** `summary.csv` and your own paragraph comparing position and heading
RMSE. Confirm that each method used the same recording for each seed. Check that
odometry RMSE is identical between slip and dropout for every seed; explain why.
Explain why sample standard deviation across seeds is not a confidence interval.

Use a different seed range in a small Python script, or at least increase
`--seeds` to 20 with a fresh output directory. Report whether the qualitative
conclusions hold without selecting only favorable seeds.

## 6. Investigate the failures

Inspect the seed-0 plots for `dropout` and `biased_absolute`.

- Mark the period with missing sensors. Why does covariance grow while error
  grows much faster? Why does position recovery take time after sensors return?
- In the biased case, which EKF assumption is broken? Why can adding a sensor
  make localization worse? Separate fixed bias from random standard deviation.
- Describe one improvement and one new failure it might introduce. For example,
  rejecting large innovations can also reject useful corrections after dropout.

**Pass condition:** explain both failures without claiming that tuning one number
will solve every case. Use measured values from your own run.

## 7. Perform one controlled ablation

Create a new JSON configuration in `configs/`. Pick one:

- Disable both absolute sensors (`heading_hz = position_hz = 0`). Confirm EKF
  means equal wheel odometry when their priors match.
- Disable only heading, then only position, keeping all other settings and seeds
  fixed. Predict which uncertainty grows before running the experiments.
- Remove encoder noise and scale bias while disabling absolute sensors. Confirm
  odometry follows truth to floating-point tolerance.

**Evidence:** your hypothesis, config, commands, measurements, and explanation.
Do not change multiple unrelated parameters and attribute the effect to one.

For a filter-tuning experiment, copy an existing run into a new run folder and
change only its saved `filter` settings. Re-evaluate the same `sensors.jsonl`.
Keep the original run as a comparison. This avoids generating an easier sensor
recording accidentally.

## 8. Make and defend your contribution

Add one modest extension you can explain: an extra path, separate heading-only
dropout experiments, an innovation plot, or an empirical uncertainty-coverage
report. Add a targeted test if the extension changes mathematics or behavior.

Update the README contribution statement to say exactly what you did and what
assistance you used. Fill the resume template using metrics from the experiments
you actually executed, with the scenario and seed count stated.

**Final review:** give a five-minute walkthrough of the data boundary, one
prediction, one correction, one successful experiment, and one failure. A strong
portfolio demonstrates understanding and honest limitations as well as code.
