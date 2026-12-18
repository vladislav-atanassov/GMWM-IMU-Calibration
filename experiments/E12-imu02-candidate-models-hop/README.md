# E12: E11's candidate gyro models in the same navigation filter on an emulated hop

> **Superseded by [E13](../E13-imu02-gmwm-contribution-hop/),** which repeats this test on 68 runs
> and compares the models run by run, with intervals. The ranking against the datasheet model and
> the full model's consistency hold there. The "lowest error" claims below rest on totals: in E13,
> the differences from the Allan-variance model are within the run-to-run spread, and at the end of
> the outage its tilt error equals full GMWM's. This record stays as run, as E13's pilot.

**Conclusion:** The models rank in the order Stebler et al. (2014) found. In the same filter, on
errors from a log none of them was fitted on, the full GMWM model (WN + 2 GM + RW) had the
lowest error in tilt, horizontal position and velocity, over the climb and at the end of the
outage. It was also the only model whose own 95% regions held its errors.

- **Tilt over the climb:** 0.080°, predicted 0.077°, 93% coverage. The Allan-variance model had
  0.088° with 83% coverage, and the datasheet model 0.154° with 43%.
- **Horizontal position at the end of the GNSS outage:** 7.40 m with 100% coverage, against
  8.60 m (85%) for the Allan-variance model and 9.17 m (80%) for the datasheet model.

Each Gauss–Markov term the reduced models drop costs both accuracy and coverage.

## Question

Stebler et al. (2014), Section VI, judge gyro models in a navigation filter. They emulate a
trajectory, add the sensor's real static errors, cut GNSS outages, and judge each model by its
actual error and by whether the filter's predicted accuracy holds it. Zhao & Zhao (2023) run
the same comparison against the Allan-variance model. How do E11's models compare when tested
this way?

## Method

- **Filter and flight:** E09's exactly. The stm32_ekf INS EKF with patches 01 and 02, flying the
  emulated hop with a 30 s GNSS outage, on 20 runs from imu_static_02's screened window. This is
  the same seed and the same errors as E09.
- **Models:** E11's, all fitted on imu_static_01, so every error the filter sees is held out:
  - the datasheet's white noise;
  - the Allan-variance model;
  - GMWM with no, one and two Gauss–Markov terms (white noise and a random walk in each).

  They reach the filter through `gyro_model.h` and nothing else.
- **Scoring:** as E09. RMSE over the climb and at the last sample before GNSS returns, the
  filter's own predicted SD, and the share of samples inside its 95% region.
- **Fit check on this log:** each model's wavelet variance against this log's 95% intervals,
  scale by scale.

## Findings

| Model | Tilt, climb | Tilt, outage end | Horizontal position, outage end | Velocity, outage end |
| --- | --- | --- | --- | --- |
| Datasheet | 0.154° / 0.040° / 43% | 0.228° / 25% | 9.17 m / 80% | 0.62 m/s / 75% |
| GMWM WN + RW | 0.113° / 0.047° / 60% | 0.215° / 25% | 9.13 m / 65% | 0.61 m/s / 65% |
| GMWM WN + GM + RW | 0.095° / 0.060° / 81% | 0.207° / 65% | 8.03 m / 90% | 0.54 m/s / 95% |
| Allan variance | 0.088° / 0.062° / 83% | 0.204° / 70% | 8.60 m / 85% | 0.57 m/s / 90% |
| **GMWM WN + 2 GM + RW** | **0.080° / 0.077° / 93%** | **0.198° / 80%** | **7.40 m / 100%** | **0.50 m/s / 100%** |

*RMSE / predicted SD / 95% coverage over the climb; RMSE / coverage at the outage end (20
samples, one per run).*

- **Ranking.** In tilt, every model beats the datasheet's. The full GMWM model is the most
  accurate in tilt, horizontal position and velocity in both segments.
  - **Roll about the vehicle axis barely depends on the gyro model:** 0.49–0.54° over the
    climb, where the Allan-variance model is lowest, and 0.38–0.44° at the outage end, where
    the full model is.
  - **Vertical position is the same for all five,** within 0.02 m.
- **Only the full model's intervals hold its errors.** Its predicted tilt SD over the climb
  (0.077°) matches its error (0.080°). Every reduced model and the Allan-variance model
  predict too little:
  - **Datasheet:** 3.9 times too little;
  - **WN + RW:** 2.4 times;
  - **Allan variance and WN + GM + RW:** about 1.5 times.

  Stebler's Section VI concludes the same: the estimated precision holds the true error only
  for the complete model.
- **The Allan-variance model sits between the one- and two-term GMWM models.** Its single
  166 s Gauss–Markov term carries the slow wander but not the 1–25 s structure.
- **Tilt at the outage end is the full model's weak spot:** 80% coverage, so 16 of 20 runs.
  That is somewhat overconfident, as E08 found at long horizons.
- **On this log's wavelet variance the full model is again closest.** It is at most 2.4 to 2.8
  times off at any scale. The Allan-variance model is up to 3.8 to 5.1 times off, and the
  datasheet's up to 53 to 140 times.

## Limits

- **Static errors only.** As in Stebler's Section VI, no vibration, g-sensitivity or
  temperature change. These results hold for the conditions the models were calibrated in.
- **One held-out log.** 93 minutes of imu_static_02, giving 20 runs and 20 outage-end samples
  per model.
- **This sensor only.** The models are the XIAO's LSM6DS3TR-C's, not the flight IMU's.

## Outputs

- [ins.csv](out/ins.csv): RMSE, predicted SD and 95% coverage per model, quantity and segment.
- [ins_trials.csv](out/ins_trials.csv): each run's errors.
- [wv_check.csv](out/wv_check.csv): each model against this log's wavelet variance.
- [ins.png](out/ins.png): run 1 through the climb, every model's error and 95% bound.
