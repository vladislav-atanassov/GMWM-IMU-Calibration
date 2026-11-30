# E10: Candidate gyro models on the fit log, checked against simulations

**Conclusion:** No candidate model passes Stebler's check on this 6.7 h log. Its wavelet
variance lies within 20 series simulated from the model at 0 to 4 of 19 scales, whichever
model. The full-covariance fits are also unusable on gyro x: they sit three to four times above
the log between 2 and 100 s. E11 repeats the fits with E01's diagonal weights, and E12 compares
those models in a filter.

## Question

[`docs/`](../../docs/) holds the two papers this project follows on testing GMWM.

- **Stebler et al. (2014)** compare nested models (white noise, one Gauss–Markov term, two) and
  validate each by simulating 20 series from it and comparing their Haar wavelet variance with
  the log's (Section V). They then judge the models in a navigation filter (Section VI).
- **Zhao & Zhao (2023)** use the Allan-variance model as their baseline.

Which of these models describe the log they are fitted on?

## Method

- **Data:** imu_static_01, 2.8 to 9.5 h: E01's window, 2,508,480 samples at 104 Hz, 19 Haar
  scales up to 5041 s.
- **GMWM:** white noise and a random walk with no, one and two Gauss–Markov terms. They are
  fitted with E04's full-covariance Haar GMWM: one covariance of the wavelet variances from 200
  bootstrap series of the largest model, shared by all three, and ranked by WIC.
- **Allan variance:** read off the same wavelet variance the conventional way (IEEE Std
  952-1997, Annex C).
  - White noise from the scales before the minimum with slope −1.
  - A random walk from the scales after it with slope +1.
  - Bias instability carried as the first-order Gauss–Markov process whose own wavelet variance
    peaks at the minimum's scale with the minimum's height.
- **Datasheet:** white noise of 5 mdps/√Hz, as E05 to E09.
- **Check:** for each model and axis, 20 series as long as the log are simulated from the model.
  Counted per axis:
  - the scales where the log's wavelet variance lies between the simulations' lowest and highest;
  - the scales where the model's wavelet variance lies inside the log's 95% interval.

## Findings

- **WIC prefers the full model on every axis** (WN + 2 GM + RW). Dropping one Gauss–Markov term
  costs 1571 (x), 2316 (y) and 3074 (z) in WIC, and dropping both costs 38,854 to 73,433.
- **No model passes the check.** The log lies within the simulations at 0 to 4 of 19 scales
  per axis for every model. With 2.5 million samples the log's interval at each fine scale is
  only a few percent wide, so any structure a model leaves out shows. This agrees with E02's J
  test, which also rejected WN + 2 GM + RW on every axis.
- **On gyro x the full-covariance fit is wrong by eye.**
  - From 2 to 100 s its wavelet variance is 3 to 4 times the log's.
  - It rises to 80 times the log's by 5000 s (random walk K = 0.43 mdps/√s against E01's 0.06).
  - Its white noise is 5.27 mdps/√Hz against E01's 3.50.

  data/README.md records a 34 Hz tone on gx that inflates its finest scale, and the full
  covariance lets that scale steer the fit. On y and z the full model follows the log from
  0.02 to about 300 s and rises above it beyond.
- **The Allan-variance reading is fragile on this log.**
  - No axis shows a +1 slope, so its random walk is zero everywhere.
  - On x the minimum falls at the last scale, so its Gauss–Markov term has a 1332 s correlation
    time and misses the 2–100 s plateau.
  - On y and z it misses the 10–300 s bump by up to five times.

## Outputs

- [models.csv](out/models.csv): every model's parameters per axis, in the experiments' units.
- [wv_check.csv](out/wv_check.csv): the check's counts per model and axis, and the largest
  log10 ratio between model and log at any scale.
- [wic.csv](out/wic.csv): the GMWM models' WIC ranking.
- [gyro_models.png](out/gyro_models.png): the log's wavelet variance with its 95% interval,
  each model's, and the spread of its 20 simulations.
