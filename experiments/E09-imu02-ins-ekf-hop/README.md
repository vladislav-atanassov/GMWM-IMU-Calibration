# E09: Integrate the GMWM gyro model into an existing INS EKF and fly it on an emulated hop

> **Superseded by [E13](../E13-imu02-gmwm-contribution-hop/)** for how much the GMWM gyro model
> adds: E13 flies E11's models and the filter with no gyro model on 68 runs and compares them
> run by run, with intervals. This record stays as run. It holds the original filter's bugs and the
> first integration, and its GMWM model (E01's x, E04's y and z) is not E11's.

**Conclusion:** The GMWM procedure applies to an existing filter as a 267-line patch. On 20
emulated hops, GMWM's gyro model halved tilt RMSE against the datasheet model with the same
patch (0.076° against 0.154°). It cut horizontal position error at the end of a 30 s GNSS
outage by 21% (7.2 m against 9.2 m). Its 95% regions covered 85–100% of samples, the datasheet
model's 25–100%. Before any of that, the filter as written needs patch 01's eight fixes. Its
accelerometer rotation and vertical sign are wrong in the BNO086's axes, and with them it
reaches 445 m of horizontal error in the outage.

## Question

Can the procedure for integrating a GMWM error model into any Kalman filter be applied to an
existing filter that was not built around it? What does it change on a flight like the
hopper's, where the filter's attitude feeds TVC and roll control?

## Setup

- **The filter.** The filter is the INS/GNSS EKF in the `external/stm32_ekf` submodule,
  compiled from its own C on the PC by [firmware/ins_ekf](../../firmware/ins_ekf/), unmodified
  or patched.
  It has ten states: NED position, velocity and a quaternion. The BNO086 accelerometer and gyro
  drive the prediction, and GNSS position and velocity correct it.
- **Four variants run on the same messages.**
  - **original:** the code as it is.
  - **fixed:** patch 01. It puts the BNO086 axes into FRD, rotates the accelerometer with
    R(q), adds gravity along NED down, and corrects the Jacobian and ∂v/∂q. It sets a diagonal
    initial covariance, starts the filter clock at the levelling, and makes the attitude
    covariance what the levelling (1°) and the yaw input (2°) know. The gyro noise stays
    the original isotropic 0.05 rad/s per sample, and there are no bias states.
  - **datasheet:** patch 01 and patch 02, the gyro model integrated by the procedure: bias
    and Gauss–Markov states, their Jacobian columns and process noise, and zero-rate updates on
    the pad. The model is the datasheet's: 5 mdps/√Hz white noise and a constant bias.
  - **gmwm:** the same patches with E01's x and E04's y and z fits on imu_static_01, as in E08.
    That is white noise, two Gauss–Markov terms per axis and a random walk, rediscretized at
    the filter's own steps.

  The datasheet and GMWM variants differ only in `gyro_model.h`. All four keep the original
  accelerometer noise of 0.3 m/s² per sample, because there is no GMWM accelerometer model
  yet.
- **The emulated flight.** It follows Stebler et al. 2014, Section VI.
  - **Pad:** 120 s still and vertical, heading 30°.
  - **Climb:** a 150 s hop to 3450 m and back, at up to 61 m/s. The upward acceleration steps
    through 3, 0, −4, −3, 0 and 4 m/s².
  - **Lateral motion:** a 0.5 m/s² lateral acceleration turning over 50 s tilts the thrust
    axis by up to 5.8°, and a ±20° roll programme with a 60 s period turns the vehicle about
    it.
  - **Sensor readings:** the vehicle axis follows the specific force. Ideal BNO086 readings at
    104 Hz are the ones the filter's own discretization integrates exactly. On perfect sensors
    and noise-free GNSS, the errors stay under 0.03° and 0.5 m.
- **Sensor errors, real and noise:**
  - Each run adds the real gyro and accelerometer errors of its own 272 s of imu_static_02's E08
    window, with the window's mean removed. That window passed the same 1.5 mg motion screen.
  - On top come a turn-on gyro bias of 0.05 °/s SD per axis and a yaw input with 2° SD.
  - GNSS comes at 5 Hz with white noise of 1.5 m horizontal, 3 m vertical and 0.1 m/s, and
    drops out from 40 to 70 s into the climb. That covers the end of the constant climb and
    the deceleration.
- **Runs.** 20 runs from consecutive stretches of the window, seed 9.
- **Scoring.** The filter's state and covariance are sampled every 0.5 s against the truth:
  - horizontal and vertical position;
  - velocity;
  - tilt, the horizontal components of the attitude error in NED;
  - roll about the vehicle axis, the vertical component.

  Each is scored over the climb (300 samples per run) and at the last sample before GNSS
  returns (one per run). Coverage is the share of samples inside the filter's own 95% region,
  χ² on the quantity's dimensions.

## Findings

- **The datasheet and GMWM variants differ only in the gyro model. GMWM's was more accurate in
  8 of 10 quantity–segment pairs, and as accurate in the other 2 (vertical position).**

  | | Climb, GMWM | Climb, datasheet | Outage end, GMWM | Outage end, datasheet |
  | --- | ---: | ---: | ---: | ---: |
  | Horizontal position [m] | 1.51 | 1.89 | 7.21 | 9.17 |
  | Velocity [m/s] | 0.135 | 0.172 | 0.49 | 0.62 |
  | Tilt [°] | 0.076 | 0.154 | 0.195 | 0.228 |
  | Roll about the vehicle axis [°] | 0.50 | 0.54 | 0.39 | 0.42 |
  | Vertical position [m] | 0.48 | 0.48 | 0.92 | 0.91 |

- **The datasheet model is overconfident in tilt.** It predicts 0.040° and has 0.154°, so only
  43% of samples fall inside its 95% region, and 25% at the end of the outage. Once the pad has
  estimated the bias, its model holds the gyro error constant. The real error keeps wandering
  on the 1–10 s scale of the GMWM Gauss–Markov terms. The filter then trusts its attitude over
  GNSS, and its velocity and position at the end of the outage are also overconfident (75% and
  80% coverage).
- **GMWM's predicted SDs match its errors.** In tilt it predicts 0.081° and has 0.076°, with 96%
  coverage. Its coverage is 85–100% everywhere except vertical position. Vertical position is
  86% in every working variant, so the gyro model has nothing to do with it.
- **The procedure's structure matters more than the numbers in it.** Fixed has the original gyro
  noise and no bias states.
  - On the pad, the turn-on bias integrates freely for two minutes.
  - Roll ends 9.4° off, and its 95% interval covers 51% of samples. Its isotropic gyro noise
    has nothing to do with that error.
  - Tilt is 0.83°, and horizontal position at the end of the outage is 74 m off.

  The datasheet variant, with the same structure as GMWM's but weaker numbers, is already 4 to
  17 times better than fixed in every pair except vertical position.
- **The unmodified filter cannot fly this.** In the BNO086's documented axes, a still 5° tilt
  gives it 1.70 m/s² of false acceleration. A climb reads as a descent. On the hop it reaches
  81 m of horizontal and 62 m of vertical RMSE over the climb, 445 m horizontally at the end of
  the outage, and 72° in roll. The four single-motion checks behind this are in
  [firmware/ins_ekf](../../firmware/ins_ekf/).
- **Its initial covariance also needed changing (patch 01, fix 8).** The original 0.1 per quaternion
  component means 36° in every direction. In the first dry run, noisy GNSS swung the tilt
  enough on the pad to turn the heading by up to 19°. The filter later learned heading in
  flight, collapsed its SD to 0.3° and stayed 5° off, so roll coverage was 0%.
- **Limits:**
  - **Static errors only.** The errors come from a bench log, so there is no engine vibration,
    g-sensitivity or temperature change.
  - **XIAO errors, not BNO086's.** The gyro errors are the XIAO's LSM6DS3TR-C's, not the
    BNO086's.
  - **Simplified GNSS and trajectory.** GNSS noise is white, and every run flies the same
    trajectory.
  - **Few outage samples.** The outage end gives one sample per run, 20 in all.
  - **Accelerometer not modelled.** Its errors are in the data but not in the filter's model.

## Outputs

Run from the repository root with `python experiments/run.py E09`. It builds the four variants
with `firmware/ins_ekf/host/build.py`, which needs gcc and git on the PATH and the
`external/stm32_ekf` submodule checked out (`git submodule update --init`).

- [ins.csv](out/ins.csv) gives, for each variant, quantity and segment, the RMSE, the filter's
  predicted SD (RMS over samples) and its 95% coverage.
- [ins_trials.csv](out/ins_trials.csv) gives each run's RMSE over the climb and its error at the
  end of the outage.
- [ins.png](out/ins.png) follows run 1 through the climb in roll, tilt and horizontal position,
  with each filter's 95% bound.
