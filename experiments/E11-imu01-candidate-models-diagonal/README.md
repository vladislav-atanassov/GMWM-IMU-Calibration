# E11: Candidate gyro models on the fit log with diagonal weights, checked against simulations

**Conclusion:** With E01's diagonal weights, the full GMWM model (WN + 2 GM + RW) describes the
fit log best. The log lies within its 20 simulations at 20 of 57 scales over the three axes,
against at most 10 for any other model. No model passes at every scale, as in E10. These are the
models E12 flies.

## Question

E10 asked which of the models the papers compare describe the log they are fitted on. Its
full-covariance GMWM fits put gyro x three to four times above the log between 2 and 100 s,
pulled by the 34 Hz tone at the finest scale. E11 asks the same question with every scale
weighted by the variance of its own estimate, as E01 fits it.

## Method

E10's method and data, with two changes:

- **GMWM fit:** each nested model (no, one and two Gauss–Markov terms, white noise and a
  random walk in each) is fitted with diagonal weights. There is no bootstrap and no WIC. The
  full model's fit is E01's exactly.
- **Allan-variance reading:** the bias-instability floor is taken at the minimum among the
  scales whose 95% interval is within a factor of 2. The last few scales average too few blocks
  to read a floor from, and on gyro x E10 read it at the last scale.

The check is unchanged: 20 series simulated from each model, and the scales where the log lies
within their spread (Stebler et al. 2014, Section V).

## Findings

| Model | x | y | z | Total |
| --- | ---: | ---: | ---: | ---: |
| GMWM WN + 2 GM + RW | 10 | 7 | 3 | **20 of 57** |
| Allan variance | 3 | 3 | 4 | 10 |
| GMWM WN + GM + RW | 2 | 2 | 1 | 5 |
| GMWM WN + RW | 2 | 1 | 2 | 5 |
| Datasheet | 0 | 1 | 0 | 1 |

*Scales (of 19 per axis) where the log's wavelet variance lies within the 20 simulations.*

- **Gyro x is fixed.** The full model now follows the log within 2–8% from 0.1 to 200 s, the
  range a 150 s hop depends on. E10's full-covariance fit was 3 to 4 times off there.
- **On y and z the full model misses between about 20 and 500 s.** The log runs above it by up
  to a factor of 2.7, as E01 found.
- **One Gauss–Markov term doesn't help on y and z.** The single term takes the sensor's
  5–13 ms low-pass correlation, not the slow one, so between 0.1 and 200 s that model falls up
  to nine times below the log.
- **The Allan-variance model now reads its floor at 630 s on every axis** (correlation time
  166 s). It still has no random walk, and it misses the 1–100 s structure that the two
  Gauss–Markov terms carry.
- **No model passes at every scale.** With 2.5 million samples the log's intervals are a few
  percent wide at fine scales, and E02's J test rejected this model family as well.

## Outputs

- [models.csv](out/models.csv): every model's parameters per axis. E12 reads it.
- [wv_check.csv](out/wv_check.csv): the check's counts per model and axis.
- [gyro_models.png](out/gyro_models.png): the log's wavelet variance with its 95% interval,
  each model's, and the spread of its 20 simulations.
