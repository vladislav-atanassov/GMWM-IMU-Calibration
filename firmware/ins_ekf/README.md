# The stm32_ekf INS EKF, replayed on the PC and patched

The filter in `external/stm32_ekf` (BNO086 and NEO-M9N on an STM32F446, FreeRTOS) is a
loosely coupled INS/GNSS EKF with ten states: NED position, NED velocity and a quaternion. The
gyroscope and accelerometer drive the prediction, and GNSS position and velocity correct it.
This folder runs that filter on the PC from its own C, unmodified or patched, so it can be
tested on emulated flights. [E09](../../experiments/E09-imu02-ins-ekf-hop/) is the first test, and
[E13](../../experiments/E13-imu02-gmwm-contribution-hop/) the final one.

`external/stm32_ekf` is a submodule of
[tu-sofia010/stm32_ekf](https://gitlab.com/tu-sofia010/stm32_ekf), pinned to the commit on its
`test` branch that the patches are written against, and is never modified. The patches hold
lines of its code, so check with its author before committing or sharing them.

## Files

| | |
| --- | --- |
| `host/ins_replay.c` | Includes the filter's `ekf_imp.c` and calls its functions in message order (the format is in the file) |
| `host/stubs/cmsis_os.h` | Just enough of CMSIS-RTOS2 to compile the filter without FreeRTOS |
| `host/build.py` | Copies the filter's two files, applies the patches of a variant, and compiles with the CMSIS-DSP sources the filter uses |
| `patches/01-fixes.patch` | Fixes, below |
| `patches/02-gyro-model.patch` | The gyro error model integrated by the GMWM procedure, below |

```sh
python firmware/ins_ekf/host/build.py original out/original.exe
python firmware/ins_ekf/host/build.py fixed out/fixed.exe -D EKF_YAW_SD_DEG=2
python firmware/ins_ekf/host/build.py gyro out/gyro.exe --model-dir <dir with gyro_model.h>
```

`matlab/ins_ekf/+ins_ekf/` drives this from MATLAB:

| | |
| --- | --- |
| `write_gyro_model` | Writes `gyro_model.h` from a GMWM fit |
| `build` | Builds a variant |
| `hop` | Emulates a flight: the truth and an ideal BNO086's readings |
| `messages` | One run of a flight as replay messages: the readings plus sensor errors, a turn-on bias, a yaw input and GNSS with an outage |
| `replay` | Runs messages through a variant |
| `score` | The replay's errors against the truth, and the filter's own covariance of each |

`runtests("matlab/ins_ekf/tests")` checks them, the last test against a built filter on perfect
sensors.

## 01: fixes

All four checks below use the BNO086's documented axes: x right, y forward, z up out of the
chip, +9.81 m/s² on z when lying flat at rest, and right-handed rates. They run without GNSS,
through the unmodified filter.

| Check | Truth | Unmodified filter |
| --- | --- | --- |
| Flat and still, 5 s | 0 | 0 |
| Still, tilted 5° about x, 5 s | 0 | 8.5 m/s east (1.70 m/s² = g sin 10°) |
| Flat, 2 m/s² up for 2 s | v_D = −4 m/s, p_D = −4 m | v_D = +4 m/s, p_D = +4 m |
| Rolled to 5° by the gyro, held 4.5 s | 0 | 8.1 m/s east |

The patch makes all four right. The rolled case is left with 9 mm/s, because the gyro sample
is held over each step. The rotation and its Jacobian match R(q) f and finite differences to
1e-14 and 6e-9.

1. **Axes.** The accelerometer and gyro samples are turned from the BNO086's axes into FRD,
   (x, −y, −z), which is the body frame the NED mechanization assumes.
2. **Levelling.** The sample at rest is the specific force, so FRD gravity is (−ax, ay, az) of
   it. The levelling formulas take gravity.
3. **Rotation into NED.** The filter rotated the accelerometer with the transpose of R(q), the
   matrix that matches its quaternion kinematics q̇ = ½ q ⊗ ω. It now uses R(q) and adds
   gravity, +g along NED down.
4. **Jacobian.** The Jacobian of R(q) f with respect to q is re-derived for the corrected rotation.
5. **∂v/∂q.** It used dt/2. v advances by a·dt, so it is dt·∂a/∂q.
6. **Initial covariance.** `arm_fill_f32` put 0.1 in every entry, a rank-1 matrix. It is now
   0.1 on the diagonal.
7. **Filter clock.** The clock now starts at the last levelling sample. It started at 0, so the
   first prediction spanned the whole time since boot.
8. **Initial attitude covariance.** 0.1 per quaternion component means 36° in every direction,
   tilt included, although the levelling knows the tilt far better. With noisy GNSS this
   swings the tilt by tens of degrees in the first second, and the large additive quaternion
   updates turn the heading by up to 19° (E09's first dry run). The covariance is now
   EKF_TILT_SD_DEG about the horizontal axes and EKF_YAW_SD_DEG about the vertical. Both are
   compile-time settings, as the yaw already is, and they are mapped to the quaternion by
   dq = ½ Ξ(q) dθ.

Not changed:
- The P update is P − KHP rather than the Joseph form, and the quaternion is not renormalized
  after a correction.
- The firmware reads `SH2_GYROSCOPE_CALIBRATED`, which already has the BNO086's own running
  bias estimate taken out. A GMWM model and the bias states of patch 02 need
  `SH2_GYROSCOPE_UNCALIBRATED` instead.
- The accelerometer noise stays at the original 0.3 m/s² per sample, because there is no GMWM
  accelerometer model yet.

## 02: the gyro error model, by the GMWM procedure

These are the procedure's steps for a sensor that drives the prediction, applied to this filter.
The state count is fixed at compile time, as the firmware's buffers are.

- **States:** gyro bias b (3) and one state per Gauss–Markov term (GYRO_N_GM, from
  `gyro_model.h`), so there are 13 + N states.
- **Prediction:** ω = sample − b − E g. The quaternion's rows gain ∂q/∂b = −(dt/2) Ξ(q) and
  ∂q/∂g = −(dt/2) Ξ(q) E. Each Gauss–Markov state decays by φ = e^(−dt/τ), computed from the
  actual dt.
- **Process noise:** the isotropic gyro term SG2 is replaced by (dt/2)² Ξ diag(R) Ξᵀ, from the
  model's white noise. To it are added the random walk's K² dt on b and σ²(1 − φ²) on each
  Gauss–Markov state.
- **Zero-rate update:** while the body is known not to rotate (`still`, the pad), each gyro
  sample corrects b and g with H = [0 I E] and the model's white noise as R, and the attitude
  is held.
- **Start:** b starts at 0 with the turn-on bias variance, which GMWM cannot give. Each
  Gauss–Markov state starts at its stationary variance.
- **Unchanged:** the GNSS update. Its H gains zero columns, and the new states are corrected
  through their covariances.

The datasheet model is the same patch with GYRO_N_GM = 0: white noise and a constant bias.
