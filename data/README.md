# Data

Every recording the experiments use. `experiments/run.py` finds a dataset in the table below
and checks the file against its SHA-256 before it runs anything, so a result always names
the exact bytes it came from.

The logs are not in git (`*.bin` is ignored): a day-long log is over GitHub's 100 MB file
limit. Ask the author for a copy.

| Dataset | File | Size | SHA-256 | Recorded | Duration | Settings |
| --- | --- | --- | --- | --- | --- | --- |
| imu_static_01 | imu_static_01.bin | 54,154,000 B | 0654d130f12efd50e960e3fb1c021c876a47f3224b1ea98a5d4ff90737831bc0 | 2026-11-04, about 09:52 to 21:27 | 11.57 h, 135,385 blocks, 0 lost | 104 Hz, ±125 dps, ±2 g |
| imu_static_02 | imu_static_02.bin | 37,536,400 B | 46bd5d8e542cdb13a6303bf24e4770f7614bfc99c23e6311ab2777ec237e8498 | 2026-11-20, ended about 18:10 | 8.02 h, 93,841 blocks, 0 lost | 104 Hz, ±125 dps, ±2 g |
| emulated_imu_02 | emulated_imu_02.bin | 18,195,268 B | 8e6bdfcba01f19a5f8b1fba10cc5921e98457fff86e0fcfc6b6f27941574df35 | 2026-12-17, about 23:17 to 00:32 | 4496 s, 17,563 blocks, 0 lost | 1 kHz emulator, noise seed 2 |

`emulated_imu.mat` is in git: the step 1 recording of the emulated IMU (see the main README),
1124 s with noise seed 1. `emulated_imu_02.mat` holds the same variables decoded from
`emulated_imu_02.bin`, plus `seed`, so `matlab/emulated_imu.m` reads it when `file` names it.

## imu_static_01

The first static log of the XIAO's LSM6DS3TR-C, recorded with `python -m gmwm record`
from the streaming firmware at d8e0894. The board lay still
on a desk. The start time is inferred from the file's last write and the log's length; the
log itself holds no clock time.

What it shows, from a check of the whole log:

- **Use 2.8 h to 9.5 h.** Before 2.8 h the temperature still rises (23.6 to 24.2 °C) and
  vibration bursts are frequent. From 9.5 h it warms again (to 25.2 °C) and the bursts
  return. In between it holds 24.2 ± 0.07 °C.
- **Vibration bursts:** ringing up to ±4 dps, mostly in gx and ay, with a 6 to 13 Hz band.
  Something knocking the desk, not the sensor.
- **A tone near 34 Hz in gx and ay the whole time,** hopping between fixed frequencies
  (32.4 to 37.3 Hz) for hours at a time: likely a motor or fan nearby. It inflates gx's
  finest wavelet scales even in the stable window.
- **The board shifts during strong bursts:** az steps 0.9 mg at 11.15 h, a 0.05° tilt.
  Through the stable window az still creeps about 1.1 mg/h, so the accelerometer needs
  a drift term or detrending.
- **gz bias follows temperature** at about 15 mdps/°C (r = 0.90 over the last 1.5 h).

## imu_static_02

- **4 to 5 h** is a quiet, contiguous window. The IMU temperature was
  28.36 ± 0.03 °C (one standard deviation). The three-axis gyro RMS
  within one-second bins was about 0.041 dps typically and never exceeded 0.054 dps.
- Between 2 and 7.5 h the temperature was fairly steady. The largest motion events
  were at 3:27:42 and 6:27:27, both with a step on the Y accelerometer. Motion bursts
  returned in the final 16 min. All times are measured from the first logged packet.
- Narrowband peaks persist in the quiet window. The strongest are around 17.5 Hz
  on gx and ay, and 42 Hz on gy and az. The 34 Hz peak on gx is also visible.

## emulated_imu_02

The second recording of the emulated IMU, four times as long as `emulated_imu.mat`: 4496 s
at 1 kHz, as many samples as 12 h at 104 Hz. Recorded with
`python -m gmwm record data/emulated_imu_02.bin --sample-time 4496s` from the emulator
firmware with `seed = 2U` in `signal_gen_config.h`. Every other setting is the one
`emulated_imu.mat` was recorded with. A different seed gives noise independent of the first
recording's, so the first recording and this one's four 1124 s quarters are five independent
records of the same model.

- The board was reset about 3 s before the first recorded block (seq 11), so the random walk
  starts near 0.
- Nothing clips: the noisy channel stays between 12,808 and 59,212 ADC counts (DAC codes
  800 to 3,700).
- The clean channel's standard deviation is 4.1 ADC counts (0.26 DAC codes). Its Haar wavelet
  variance stays at least 10^6 below the noisy channel's at every scale.
