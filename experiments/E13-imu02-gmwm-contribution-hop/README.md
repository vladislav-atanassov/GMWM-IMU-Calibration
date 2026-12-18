# E13: What the GMWM gyro model adds to the INS EKF's accuracy on the emulated hop

**Conclusion:** On 68 emulated hops with real, held-out gyro errors, GMWM's gyro model, integrated into the stm32_ekf INS EKF by the GMWM procedure, halved the tilt error over the climb against the datasheet's model in the same filter (RMSE ratio 0.51, 95% interval 0.48–0.56, lower in 62 of 68 runs). It also cut horizontal position and velocity error at the end of the 30 s GNSS outage by about 30%. Against the same filter with no gyro model, its horizontal position, velocity, tilt and roll errors fell 10 to 22 times. Against the Allan-variance model, GMWM's tilt error over the climb was 6.5% lower, and lower in 47 of 68 runs, but the interval fixed in advance as the test (0.864–1.004) reaches 1, so higher accuracy than Allan variance is not established. What GMWM does give over Allan variance is a filter that knows its own error. Its tilt RMSE over its own predicted SD is 0.86 over the climb and 1.07 at the end of the outage, with 96% and 93% coverage. For Allan variance these are 1.15 and 1.44, with 90% and 85% coverage.

This is the final hop experiment. It replaces E09 and E12, which stay as recorded: E09 found the original filter's bugs and integrated the gyro model, and E12 was the 20-run pilot for this test.

## Question

How much of the navigation filter's accuracy on the hop comes from GMWM's gyro model? The answer depends on what GMWM replaces, so the full GMWM model (white noise, two Gauss–Markov terms and a random walk) is compared with each alternative in the same filter:

| Against | What the comparison isolates |
| --- | --- |
| No gyro model | The whole procedure: bias and Gauss–Markov states, zero-rate updates on the pad, and GMWM's numbers |
| The datasheet's model | GMWM's numbers, in the same filter structure |
| The Allan-variance model | GMWM against the usual data-driven alternative |
| GMWM with fewer Gauss–Markov terms | The Gauss–Markov terms |

The filter's attitude feeds the hopper's TVC and roll control, so tilt over the climb is the primary quantity.

## Results

### Accuracy: full GMWM against each alternative

Full GMWM's RMSE as a fraction of the alternative's, on the same 68 runs. Below 1 favors GMWM. The 95% interval comes from resampling whole runs. The last number is the count of runs in which GMWM's own error was lower.

| Against | Tilt, climb | Tilt, outage end | Horizontal position, outage end | Velocity, outage end |
| --- | --- | --- | --- | --- |
| No gyro model | 0.083 [0.068, 0.101], 68 | 0.070 [0.052, 0.089], 68 | 0.090 [0.074, 0.111], 67 | 0.078 [0.063, 0.097], 67 |
| Datasheet | **0.512 [0.478, 0.555], 62** | 0.803 [0.705, 0.895], 45 | 0.678 [0.587, 0.792], 46 | 0.704 [0.608, 0.821], 46 |
| Allan variance | **0.935 [0.864, 1.004], 47** | 1.007 [0.892, 1.119], 34 | 0.912 [0.808, 1.019], 42 | 0.933 [0.824, 1.046], 41 |
| GMWM WN + RW | 0.692 [0.647, 0.744], 57 | 0.871 [0.785, 0.960], 44 | 0.737 [0.654, 0.833], 45 | 0.764 [0.674, 0.861], 45 |
| GMWM WN + GM + RW | 0.841 [0.814, 0.876], 54 | 0.939 [0.893, 0.990], 43 | 0.884 [0.828, 0.951], 43 | 0.896 [0.838, 0.965], 44 |

*The two primary comparisons are in bold. Wins are out of 68 runs.*

![Full GMWM's RMSE as a fraction of each other model's, with 95% intervals](out/ins_gain.png)

- **Against no gyro model:** errors 10 to 22 times smaller in horizontal position, velocity, tilt and roll, in 67 or 68 of 68 runs. Without bias states the turn-on bias integrates freely on the pad. Roll RMSE over the climb is then 8.9°, while the filter predicts 2.7°, and horizontal position at the end of the outage is 73 m off. Vertical position is only 1.3 to 2.5 times worse.
- **Against the datasheet model,** with the same states and updates:
  - GMWM halves the tilt error over the climb, which is the primary result.
  - Horizontal position and velocity are about 30% lower, over the climb and at the end of the outage, with intervals that stop at 0.79 to 0.82.
  - Tilt at the end of the outage is 20% lower.
- **Against the Allan-variance model:**
  - Tilt over the climb is 6.5% lower, and lower in 47 of 68 runs (sign test p = 0.002). But the test fixed in advance is the aggregate RMSE ratio's interval, which reaches 1.004, so the primary claim fails by a narrow margin.
  - Horizontal position and velocity are 7 to 9% lower, with intervals that reach 1.01 to 1.05.
  - Tilt at the end of the outage is the same (1.007).
  - So GMWM's tilt error over the climb was lower in most runs, but every RMSE ratio against Allan variance has an interval that includes 1. This test does not separate the two in accuracy.
- **Each Gauss–Markov term adds accuracy.** Against GMWM with none and with one, every interval in the table lies below 1.
- **Roll and vertical position barely depend on the gyro model**, as long as there is one. Over the climb, roll RMSE is 0.52 to 0.56° and vertical position 0.47 m for every model. Allan variance is slightly better in roll over the climb (ratio 1.028, interval 0.999 to 1.049).

### Consistency: does the filter know its own error?

| Gyro model | Tilt, climb [°] | Tilt, outage end [°] | Horizontal position, outage end [m] | Velocity, outage end [m/s] | Roll, climb [°] |
| --- | --- | --- | --- | --- | --- |
| No gyro model | 0.800 / 0.868 / 94% | 2.27 / 97% | 73.2 / 99% | 5.71 / 99% | 8.90 / 2.70 / 49% |
| Datasheet | 0.130 / 0.040 / 52% | 0.197 / 41% | 9.77 / 69% | 0.635 / 72% | 0.564 / 0.621 / 93% |
| Allan variance | 0.071 / 0.062 / 90% | 0.157 / 85% | 7.26 / 94% | 0.479 / 96% | 0.519 / 0.633 / 96% |
| GMWM WN + RW | 0.096 / 0.047 / 70% | 0.181 / 49% | 8.98 / 72% | 0.585 / 75% | 0.542 / 0.621 / 94% |
| GMWM WN + GM + RW | 0.079 / 0.061 / 87% | 0.168 / 74% | 7.49 / 91% | 0.499 / 96% | 0.541 / 0.645 / 96% |
| **GMWM WN + 2 GM + RW** | **0.067 / 0.077 / 96%** | **0.158 / 93%** | **6.62 / 99%** | **0.447 / 99%** | **0.533 / 0.659 / 96%** |

*Over the climb: RMSE / the filter's own predicted SD / share of samples inside its 95% region. At the outage end: RMSE / coverage, with one sample per run. A consistent filter covers about 95%.*

![Each model's RMSE over its own predicted SD, with 95% intervals](out/ins_consistency.png)

- **Of the filters with a gyro model, only full GMWM's tilt region holds its errors both over the climb and at the outage end.** The filter with no gyro model is also consistent in tilt, but its tilt error is 12 times larger, and it is overconfident in roll by a factor of 3.3.
  - Its tilt RMSE over predicted SD is 0.86 [0.73, 1.01] over the climb and 1.07 [0.81, 1.34] at the outage end.
  - Allan variance's is 1.15 [0.99, 1.31] over the climb, and 1.44 [1.14, 1.77] at the outage end, where it is clearly overconfident.
  - The datasheet model's is 3.29 over the climb and 3.93 at the outage end. With a constant bias, its filter believes its attitude to 0.04°, while the real error is 0.13°.
- **Full GMWM errs on the safe side in position and velocity.** Its RMSE over predicted SD is 0.73 to 0.78, so it predicts 28 to 37% more error than it makes, and covers 95% or more.
- **Coverage follows the model's completeness.** Each Gauss–Markov term dropped from GMWM moves tilt coverage over the climb from 96% to 87% to 70%.
- **E12's pilot result holds:** only the complete model's covariance contains its error.

### Where in the flight the difference arises

![RMS error and the filter's predicted SD over all runs through the climb](out/ins_climb.png)

- **Before the outage (0–40 s):** full GMWM has the lowest tilt error. The datasheet filter's grows fastest, because its model holds the bias constant while the real error wanders on GMWM's 1–25 s Gauss–Markov scales.
- **In the outage (40–70 s):** tilt grows for all three. GMWM and Allan variance reach the same error. GMWM's predicted SD follows its error, while Allan variance's falls behind its own. That gap is its overconfidence at the outage end.
- **After GNSS returns:** GMWM and Allan variance recover within seconds. The datasheet filter's tilt error keeps rising to 0.18° at 95 s and is still 0.09° at 150 s. Its covariance says its attitude is right to 0.045°, so the GNSS corrections go to other states.

## Method

- **Filter.** The stm32_ekf INS/GNSS EKF in `external/stm32_ekf`, compiled from its own C by [firmware/ins_ekf](../../firmware/ins_ekf/):
  - patch 01, E09's fixes, in every variant;
  - patch 02, the gyro model integrated by the GMWM procedure: bias and Gauss–Markov states, and zero-rate updates on the pad.
- **Six variants on the same messages:**
  - **No gyro model:** patch 01 only, with the original isotropic gyro noise of 0.05 rad/s per sample and no bias states.
  - **Datasheet, Allan variance, GMWM WN + RW, WN + GM + RW and WN + 2 GM + RW:** E11's models, fitted on imu_static_01. Through patch 02 they differ only in `gyro_model.h`, and every error the filters see comes from a log the models were not fitted on.
- **Flight.** E09's hop, after Stebler et al. (2014), Section VI:
  - a 120 s pad hold, then a 150 s climb to 3450 m at up to 61 m/s;
  - tilt up to 5.8° and a ±20° roll programme;
  - GNSS at 5 Hz, with white noise of 1.5 m horizontal, 3 m vertical and 0.1 m/s, and out from 40 to 70 s into the climb.
- **Sensor errors.** Each run adds the real gyro and accelerometer errors of its own 272 s of imu_static_02, with that stretch's mean removed. On top come:
  - a turn-on gyro bias of 0.05 °/s SD per axis;
  - a 2° SD error on the yaw input.
- **Runs.**
  - The span is 2 to 7.5 h, where the IMU's half-hour mean temperature stayed between 28.3 and 28.4 °C.
  - 13 of its 19,800 seconds fail the 1.5 mg accelerometer motion screen. Every whole flight that fits between them is a run: 68 runs.
  - 20 of them overlap E12's stretch of the log (3.46 to 5.02 h).
- **Scoring,** as in E09 and E12:
  - the state and covariance every 0.5 s, against the emulated truth;
  - RMSE over the climb (300 samples per run) and at the last sample before GNSS returns (one per run);
  - coverage: the share of samples inside the filter's own 95% region, χ² on the quantity's dimensions.
- **Statistics,** fixed in `config.json` before the run:
  - **Primary:** tilt RMSE over the climb, full GMWM against the datasheet model and against the Allan-variance model.
  - **Statistic:** the ratio of the two RMSEs over all runs, with a 95% percentile bootstrap interval from 10,000 resamples of whole runs. Runs are the unit because, within a run, every variant gets the same errors and draws.
  - **Claim rule:** GMWM is called more accurate when the interval lies below 1. Needing both primary comparisons to pass before claiming "more accurate than both" is an intersection–union test, which needs no multiplicity adjustment.
  - **Secondary:** every other comparison is reported with the same interval, plus the wins and a two-sided sign test on them.
  - **Consistency:** each variant's RMSE over its own predicted SD, with the same interval.

### What changed from E09 and E12

- **One experiment for the hop.** E09's filter without a gyro model and E12's five models fly together. The flight inputs and scoring that E09 and E12 each copied now live in `matlab/ins_ekf` (`messages`, `score`), with tests in `matlab/ins_ekf/tests`. With E12's settings, the shared code reproduces every one of E12's recorded per-run errors to a relative 4.5e-10.
- **68 runs instead of 20.** E12's 20 runs could not separate GMWM from Allan variance in tilt, and a power estimate from them asked for about 70 runs.
- **Each run's own mean is removed, not the window's.** Over 2 to 7.5 h the y accelerometer's mean moves from −19.9 to −24.5 mg, with steps at the two motion events. Against a window mean, a run would level with up to 2.6 mg of offset, about 0.15° of tilt error that no gyro model could touch. The filter has no accelerometer bias states, so the constant accelerometer error is set to zero. The constant gyro error is the drawn turn-on bias.
- **Paired by run, with intervals.** E09 and E12 reported totals only.

## Limits

- **Not independent of the pilot.**
  - 20 of the 68 runs reuse E12's stretch of the log, with new draws and a different mean removal.
  - The 48 runs outside it give the same picture: against the datasheet model 0.511 [0.460, 0.571], and against Allan variance 0.937 [0.856, 1.015].
  - These are in `ins_paired.csv` as `outside_pilot`.
- **One log, one trajectory.** The runs come from one day of one board and fly the same hop. Adjacent runs can share the slowest error processes, and the bootstrap treats them as independent.
- **Static errors only.** As in Stebler's Section VI, the errors come from a bench log, with no engine vibration, g-sensitivity or temperature change. The results hold for the conditions the models were calibrated in.
- **This sensor, not the flight IMU.** The errors and models are the XIAO's LSM6DS3TR-C's, not the BNO086's.
- **The accelerometer is not modelled.**
  - The filter keeps the original accelerometer noise of 0.3 m/s² per sample. That is about 47 times the LSM6DS3TR-C's (90 µg/√Hz at 104 Hz is 0.0064 m/s²).
  - The filter therefore leans on its gyro, so the gyro model may matter less in position and velocity once the accelerometer is modelled too.
- **The outage end is one sample per run.** Its coverages rest on 68 samples, and its intervals are wide.

## Outputs

Run from the repository root with `python experiments/run.py E13`. It builds the six variants with `firmware/ins_ekf/host/build.py`, which needs gcc and git on the PATH and the `external/stm32_ekf` submodule checked out. It took 22 minutes.

- [ins.csv](out/ins.csv): RMSE, predicted SD and 95% coverage per variant, quantity and segment.
- [ins_paired.csv](out/ins_paired.csv): full GMWM against each other variant. It gives the RMSE ratio with its bootstrap interval, the wins and the sign test, over all runs and outside the pilot's stretch.
- [ins_consistency.csv](out/ins_consistency.csv): each variant's RMSE over its own predicted SD, with its interval.
- [ins_trials.csv](out/ins_trials.csv): each run's RMSE over the climb and its error at the end of the outage, per variant.
- [ins_gain.png](out/ins_gain.png), [ins_consistency.png](out/ins_consistency.png), [ins_climb.png](out/ins_climb.png): the figures above.
