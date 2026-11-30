# E08: Does the GMWM gyro model improve an attitude filter?

**Conclusion:** With the GMWM gyro model, the filter's 95% intervals for rotation about z, the
axis gravity does not observe, covered 94–96% of windows, against 24–53% with the datasheet
model, and its RMSE there was 32%, 35% and 10% lower at 10, 60 and 300 s.

## Question

E06 and E07 track the gyro bias of one axis at a time. Does the GMWM noise model still help
when it drives a full attitude filter, gyro and accelerometer together, and does the filter's
own uncertainty describe its errors?

## Setup

- The filter is the multiplicative EKF in [matlab/mekf](../../matlab/mekf/). Its state is the
  attitude error, the gyro bias and one state per Gauss–Markov term. It carries the GMWM
  model exactly as GMWM fits it, as per-sample white noise, AR(1) terms and a random walk.
  Its tests check it against simulated data with known truth.
- Run the filter twice on the same samples. The only difference between the two runs is
  the gyro model:
  - **GMWM:** E01's X model and E04's Y and Z models, as in E06, every Gauss–Markov term
    as its own state.
  - **Datasheet:** white noise of 5 mdps/√Hz (Table 3, typical) and a constant bias, as in
    E05. This is the filter one would build from the datasheet alone.
- Both runs use the datasheet's accelerometer noise, 90 µg/√Hz, and update with every
  accelerometer sample as the direction of gravity.
- Replay E07's window and schedule: 03:27:44–05:01:00 of `imu_static_02`, after the same
  1.5 mg motion screen. The first 60 s are a zero-rate reference. After that, 10 s
  references alternate with 10, 60 or 300 s without one. A reference tells the filter
  the board is not rotating, so the gyro reads only its errors, and the attitude holds.
  Each horizon starts its own replay.
- Score each stretch without a reference by the rotation the estimate accrues over it, in
  the body frame at its start. The board lies still, so the true rotation relative to the
  bench is zero. The Earth's rotation is constant on the bench, and the bias states absorb it.
- The filter starts level from the first second of accelerometer data. The starting SDs are
  1° in tilt, 1° in heading and 1 °/s in bias.
- The board lies nearly flat, so body z is close to vertical, the axis that gravity does not
  observe. x and y tilt is corrected by every accelerometer sample.
- The filter's covariance of each window's error gives a predicted SD. Its 95% coverage is
  the share of windows within ±1.96 SD.

## Findings

- **About z** (276, 79 and 17 windows), the GMWM model's RMSE was 0.0205°, 0.0984° and
  0.649° at 10, 60 and 300 s, against 0.0304°, 0.151° and 0.721°. Its predicted SDs, 0.0207°,
  0.111° and 0.623°, match its errors. The datasheet model predicted 0.0113°, 0.0299° and
  0.111°, three to six times too small.
- **The vertical axis reduces to E07's single-axis problem, and the filter reproduces E07.**
  E07's GMWM tracker had 0.0205°, 0.0979° and 0.643°, and its mean of all reference samples, the
  constant-bias estimate, had 0.0307°, 0.152° and 0.720°. That is a check of the filter on real
  data against code written separately.
- **About x and y** the accelerometer corrects the tilt at every sample, and errors stay below
  0.02° with either model. GMWM had the lower RMSE in all six comparisons, by 1% to 29%. Its
  95% intervals covered 85–95% of windows, so it is somewhat overconfident in tilt at 60 and
  300 s. The datasheet model covered 35–83%.
- **The accelerometer model is the weak part.** Both runs use the datasheet's white noise. Its
  normalized innovations averaged 1.0 where 2 means the model is right, so the board's
  per-sample accelerometer noise is lower than the datasheet's. The tilt intervals still fall
  short at long horizons, which points to slower accelerometer errors that white noise
  leaves out.
- **The zero-rate updates check the gyro model sample by sample.** Their normalized
  innovations averaged 3.3 with GMWM, where 3 means the model is right, and 1.4 with the
  datasheet, whose 5 mdps/√Hz is above this board's noise.
- **Over all three axes jointly**, the accrued rotation's mean normalized error was 3.2, 4.5 and
  7.8 with GMWM at 10, 60 and 300 s, where 3 means consistent, and 11, 33 and 61 with the
  datasheet. At 300 s GMWM's RMSE is 1.03, 1.12 and 1.04 times its predicted SD on x, y
  and z. Each axis alone is close, so most of the excess lies in how the covariance couples
  the axes. This experiment does not break that down further.

## Outputs

Run from the repository root with `python experiments/run.py E08`.
[attitude.csv](out/attitude.csv) reports, for each axis and horizon, the RMSE of the accrued
rotation and the filter's predicted SD and 95% coverage for both models, and GMWM's reduction
in RMSE. [attitude_trials.csv](out/attitude_trials.csv) gives every window's rotation and
predicted SD. `log.txt` adds the mean normalized error of the accrued rotation (3 if the filter
is consistent) and the mean normalized innovations of the accelerometer (2) and zero-rate (3)
updates.
