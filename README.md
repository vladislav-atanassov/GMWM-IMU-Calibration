# GMWM IMU Calibration

Use the Generalized Method of Wavelet Moments (GMWM) to identify an IMU's stochastic error model from real data. Then turn that model into the noise parameters of a Kalman filter.

Hardware: a NUCLEO-H755ZI-Q (STM32H755) for the step 1 warm-up, then a Seeed Studio XIAO nRF52840 Sense and its LSM6DS3TR-C 6-axis IMU. Firmware in C, analysis in MATLAB, and in R for SMAC-Group's reference GMWM (simts).

## Status

The Nucleo emulates a static MEMS IMU. From one 19 min recording, GMWM recovers the white noise within 0.2% and both Gauss-Markov standard deviations within 5%. The correlation times sit 14% and 45% low, and the random walk 29% low, within the spread of one recording this long. A real IMU needs a longer log, or several logs.

The XIAO streams the LSM6DS3TR-C's raw gyro, accelerometer, and temperature. `python -m gmwm record` saves that stream for MATLAB.

Each analysis is an experiment in [experiments/](experiments/), with its data, code, and outputs. [RESULTS.md](RESULTS.md) compares them side by side.

![Controller setup: TIM6 triggers DAC1 and ADC2, DMA moves samples through AXI SRAM, and blocks stream over USART3 and the ST-LINK to the PC](assets/controller-setup.excalidraw.svg)

TIM6 ticks at 1 kHz and triggers both DAC channels and an ADC2 scan of both on the same tick, all inside the chip. Every 256 ticks the CM7 sends one 1036-byte packet over USART3, and the ST-LINK passes it to the PC as a virtual COM port.

## Steps

1. **Emulated IMU.** The DAC generates a constant level and the same level with a known IMU noise model added: white noise, two Gauss-Markov processes, and a random walk, at the levels of an LSM6DS3TR-C gyro. The ADC samples both and streams them to MATLAB, where GMWM has to recover the model.
2. **Stream the IMU.** Firmware for the XIAO that reads the LSM6DS3TR-C's raw gyro, accelerometer, and temperature and streams them to the PC over USB.
3. **Real IMU data.** Long static logs from the XIAO, GMWM fitted to each gyro axis (E01 to E04), and its drift prediction checked on a second log (E05). The accelerometer has no GMWM model yet.
4. **Kalman filters.** The fitted model as filter states: a gyro bias tracker (E06, E07), an attitude EKF (E08), and an existing INS/GNSS EKF flown on an emulated hop (E09).
5. **Compare.** GMWM against the Allan-variance and datasheet models, tested as Stebler et al. (2014) and Zhao & Zhao (2023) test them (E10 to E12). Then measure what GMWM adds to the navigation filter's accuracy on 68 emulated hops (E13).

## Gyro experiments

The replay experiments use a noise profile fitted on `imu_static_01` and evaluate it on static windows from `imu_static_02`. E05 compares drift predictions with a datasheet white-noise model. E06 and E07 give a Kalman bias tracker intermittent zero-rate references and measure the angle error between references.

![Gyro experiment workflow. E01, E02, and E04 fit the first log. The replay profile uses X from E01 and Y and Z from E04. The second log feeds a separate fit in E03 and the replay tests in E05 through E07.](assets/gyro-experiments.excalidraw.svg)

The SVG contains the editable Excalidraw scene.

GMWM improved the drift prediction score in 11 of 12 axis–horizon comparisons. The Kalman bias tracker reduced endpoint angle RMSE versus the best baseline in 6 of 9 comparisons in E06 and 9 of 9 in E07. [Results and figures](RESULTS.md#e05-stationary-gyro-drift-on-imu_static_02-4-to-5-h) · [Experiment runner](experiments/README.md#run)

E08 runs E07's replay through a full attitude filter, gyro and accelerometer together, once with the GMWM gyro model and once with the datasheet's. With GMWM the filter's 95% intervals for rotation about the vertical covered 94–96% of windows, against 24–53% with the datasheet model, and its RMSE there was 10–35% lower. [Results](RESULTS.md#e08-attitude-filter-on-imu_static_02-346222-to-501667-h)

E09 integrates the gyro model into an existing INS/GNSS EKF, the [external/stm32_ekf](external/stm32_ekf) submodule patched by [firmware/ins_ekf](firmware/ins_ekf/), and flies it on an emulated hop with `imu_static_02`'s real errors. GMWM's model halved tilt RMSE against the datasheet's (0.076° against 0.154°), and its 95% regions covered 85–100% of samples against 25–100%. [Results](RESULTS.md#e09-navigation-filter-on-an-emulated-flight-with-the-errors-of-imu_static_02-346222-to-501667-h)

E10 to E12 compare the models the way Stebler et al. (2014) and Zhao & Zhao (2023) do: GMWM with no, one and two Gauss–Markov terms, the Allan-variance model and the datasheet's, fitted on `imu_static_01`, checked against series simulated from each, then flown in the same filter on `imu_static_02`. Only the full GMWM model held its errors inside its own 95% regions: tilt 0.080° against a predicted 0.077°, 93% coverage, where the datasheet model had 0.154° and 43%. [Results](RESULTS.md#e12-navigation-filter-on-an-emulated-flight-with-the-errors-of-imu_static_02-346222-to-501667-h)

E13 is the final hop experiment and replaces E09 and E12. It flies E11's models, and the filter with no gyro model, on 68 runs from `imu_static_02`, and compares them run by run, with bootstrap intervals.
- **Against the datasheet model** in the same filter, GMWM's model halved the tilt error over the climb (RMSE ratio 0.51, 95% interval 0.48–0.56, lower in 62 of 68 runs). It also cut position and velocity error at the end of the GNSS outage by about 30%.
- **Against the Allan-variance model,** its tilt error was 6.5% lower and lower in 47 of 68 runs, but the interval reaches 1.004, so the accuracy gain is not established.
- **What it adds over Allan variance is consistency.** Only its filter's 95% regions held its tilt errors, with 96% and 93% coverage over the climb and at the end of the outage, against Allan variance's 90% and 85%.

[Report](experiments/E13-imu02-gmwm-contribution-hop/)

## Repository layout

```text
.
├── firmware/                         by purpose, then by board
│   ├── common/
│   │   └── stream/                   packet format to the PC, shared by every board
│   ├── ins_ekf/                      PC replay and patches of external/stm32_ekf's INS EKF
│   ├── imu-emulator/                 step 1: emulates an IMU with a known noise model
│   │   └── nucleo-h755zi-q/          STM32CubeMX dual-core CMake project
│   │       ├── GMWM-IMU-Calibration.ioc  peripheral setup
│   │       ├── CM7/
│   │       │   └── App/              hand-written firmware
│   │       │       ├── SignalGen/
│   │       │       │   └── signal_gen_config.h  experiment settings
│   │       │       ├── SensorEmulator/
│   │       │       └── Stream/       sends stream packets over USART3
│   │       └── CM4/                  second core, unused; waits in Stop mode
│   └── imu-streamer/                 step 2: streams a real IMU
│       └── xiao-nrf52840-sense/      Zephyr application (nRF Connect SDK)
│           ├── CMakeLists.txt
│           ├── prj.conf              Kconfig options
│           ├── app.overlay           devicetree: a larger USB TX buffer
│           ├── include/
│           │   ├── app_config.h      acquisition settings
│           │   └── Imu/              LSM6DS3TR-C registers; the stream payload
│           └── src/
│               ├── Imu/              LSM6DS3TR-C over i2c0; FIFO to sample blocks
│               ├── Stream/           sends stream packets over USB CDC ACM
│               └── main.c
├── matlab/
│   ├── wavelets/                     fit, simulate and evaluate gyro noise profiles
│   ├── mekf/                         attitude EKF from gyro and accelerometer with a GMWM gyro model, and its tests
│   ├── ins_ekf/                      builds and replays firmware/ins_ekf; writes its gyro model; emulates and scores a hop
│   ├── record_imu.m                  captures a fixed duration of samples with the Python recorder
│   ├── emulated_imu.m                fits GMWM to the emulated IMU: recorded or simulated
│   ├── imu_noise.m                   records a short static log from the XIAO and plots its noise
│   ├── read_imu_log.m                loads a raw recording or decoded dataset
│   └── view_imu_log.m                plots an IMU log and its wavelet variance
├── experiments/                      one folder per experiment with its config and outputs
│   ├── run.py                        runs an experiment and rebuilds RESULTS.md
│   └── lib/                          helpers the experiment scripts call
├── RESULTS.md                        every experiment's results side by side (generated)
├── data/                             recordings; README.md lists them with checksums
├── external/
│   ├── simts/                        submodule: SMAC-Group's R package with the reference GMWM
│   └── stm32_ekf/                    submodule: the INS/GNSS EKF that E09, E12 and E13 patch and fly
├── tools/
│   └── gmwm/                         builds and flashes the Nucleo, records and decodes both streams
├── presentation/                     lecture on wavelets and GMWM (PDF, in Bulgarian)
├── assets/
└── .githooks/
```

## Getting started

You need:

- Arm GNU Toolchain (`arm-none-eabi-gcc`; 14.2 is used here), CMake 3.22 or newer, and Ninja
- STM32CubeProgrammer, to flash through the board's ST-LINK
- nRF Connect SDK v3.2.1 and its toolchain, for the XIAO. The nRF Connect for VS Code extension installs both (to `C:/ncs` by default), and it works in Cursor too
- Python 3.10 or newer
- MATLAB with Optimization Toolbox for calibration (tested on R2025a). [Full covariance experiments](experiments/README.md#full-covariance-and-model-selection) have additional dependencies.
- R 4.5 and Rtools45, for the experiments that use simts (see [experiments/README.md](experiments/README.md#r))
- clang-format 21 or newer, for the pre-commit hook

Once per clone:

```sh
git submodule update --init            # fetches external/simts and external/stm32_ekf
pip install -e .                       # installs the gmwm CLI and pyserial
git config core.hooksPath .githooks    # turns on the format check
```

### Emulator: NUCLEO-H755ZI-Q

Build, flash, and watch the stream:

```sh
python -m gmwm flash-monitor
```

| Command | What it does |
| --- | --- |
| `python -m gmwm build` | Builds both cores with the `Debug` preset |
| `python -m gmwm clean` | Deletes the build folders |
| `python -m gmwm flash` | Builds, then flashes and verifies both cores over SWD |
| `python -m gmwm monitor` | Prints one line per streamed block: clean range, noise mean and std (`-p` port, `-b` baud). Works for the XIAO too |
| `python -m gmwm flash-monitor` | `flash`, then `monitor` |

### IMU streamer: XIAO nRF52840 Sense

Run these in a terminal with the nRF Connect SDK v3.2.1 toolchain on its PATH, such as the **nRF Connect** terminal profile that the extension adds to the editor's terminal menu. From `firmware/imu-streamer/xiao-nrf52840-sense/`:

```sh
west build -b xiao_ble/nrf52840/sense -d C:/gmwm-build/xiao-nrf52840-sense   # build
west flash -d C:/gmwm-build/xiao-nrf52840-sense -r uf2                       # flash
```

The build goes to `C:/gmwm-build/`, outside the repo. On Windows, Zephyr's build tree is so deep that a build folder inside the repo makes object paths longer than the 260-character limit. `CMakeLists.txt` stops with this command in its message if the build folder's path is longer than 90 characters. In the nRF Connect panel, set the build configuration's build directory to the same folder.

To flash, double-press the XIAO's reset button first. The bootloader then shows up as a USB drive (`XIAO-SENSE`), and `west flash` copies `zephyr.uf2` onto it.

The board shows up as a USB serial port with USB ID `2fe3:0004`. The baud rate doesn't matter.

#### What it streams

The IMU's own clock paces the samples. The LSM6DS3TR-C writes each gyro and accelerometer sample to its 4 KB FIFO, and the firmware drains the FIFO over I2C every 10 ms. Each block of 32 samples goes out as one stream packet (source `STREAM_SRC_LSM6DS3TRC`) with the IMU's temperature. A slow poll or a slow PC delays samples but doesn't lose them. If samples are lost anyway, because the FIFO overflowed, an I2C read failed, or USB dropped bytes, a block number is missing, so the PC sees the gap.

Every packet also carries the IMU's `CTRL1_XL` and `CTRL2_G` register values, so the PC reads the sample rate and full scales from the data itself. The settings are in `firmware/imu-streamer/xiao-nrf52840-sense/include/app_config.h`:

| Setting | Default | |
| --- | --- | --- |
| `IMU_ODR` | 104 Hz | gyro, accelerometer, and FIFO rate, 12.5 Hz to 1.66 kHz |
| `IMU_GYRO_FS` | ±125 dps | 4.375 mdps per code, the finest |
| `IMU_ACCEL_FS` | ±2 g | 0.061 mg per code, the finest |
| `IMU_FRAMES_PER_BLOCK` | 32 | samples per packet |

The red LED toggles with every packet. If it stays on, the IMU could not be set up, and the firmware prints why to the USB port once a second.

#### Record

Watch the stream:

```sh
python -m gmwm monitor          # one line per block: mean gyro [dps], mean accel [g], temperature
```

Record a log, here for 3 hours:

```sh
python -m gmwm record data/imu_static_01.bin -t 3h
```

`-t` takes values like `3h`, `90m`, or `1h30m`. Leave it out to record until Ctrl+C. The recorder writes each packet as it arrives, so a crash keeps everything before it. It keeps Windows awake while recording, prints progress every 10 s, and reports every gap. At the end it times the IMU's sample rate against the PC clock.

For GMWM, keep the board still and keep its temperature steady. Reset it just before recording, since the gyro bias settles after power-up. Close the monitor first, since the COM port has one owner.

MATLAB calls `python -m gmwm` for raw files and live capture. Install the package in the Python environment on MATLAB's system path. For repeated analyses, decode once from the repository root.

```sh
python -m gmwm decode data/imu_static_01.bin data/cache/steady.json --window 10080 34200
```

From `matlab/`, either of these reads the same samples. Keep the decoded JSON and its companion sample file together.

```matlab
imu = read_imu_log("../data/imu_static_01.bin", [2.8 9.5] * 3600);
imu = read_imu_log("../data/cache/steady.json");  % loads directly in MATLAB
```

The optional window keeps one part of the log, in seconds since its first sample. Use it to drop the warm-up and any stretch with vibration or a temperature ramp, because both bias the wavelet variance. The log itself stays as recorded.

`view_imu_log.m` plots a log against time, plus each axis's Haar wavelet variance. Set `window` at its top. Check that `imu.lost` is 0 before you fit: `gyro` and `accel` run straight across any gaps.

## Run GMWM

For a stationary recording, fit each axis in degrees per second. The three profiles can go straight into the attitude filter or the INS header writer.

```matlab
addpath("wavelets", "mekf");
assert(imu.lost == 0);
profile = arrayfun(@(a) fit_gyro(imu.gyro(:,a), imu.fs), 1:3);
noise = mekf.gyro_model(profile, imu.fs);
```

`fit_gyro(rate, fs, nGM)` fits white noise, zero to two Gauss–Markov processes (default two), and a random walk with diagonal weights. Each axis has four fields.

| Field | Physical quantity | Unit |
| --- | --- | --- |
| `density` | One-sided white noise density | mdps/√Hz |
| `tc` | Correlation times, fastest first | s |
| `std` | Stationary standard deviations in the same order | mdps |
| `K` | Random walk coefficient | mdps/√s |

`simulate_gyro(profile(1), imu.fs, N)` generates N rates in dps. `gyro_wvar(profile(1), tau, imu.fs)` predicts the Haar variance in dps² for widths in samples.

If you already have Haar variances, `fit_gyro_wvar(nu2, tau, V, fs, nGM, walk)` returns the same profile. Pass the variances in dps², widths in samples, and either the diagonal or the full covariance of the estimates in dps⁴. Set `walk` to `false` to omit the random walk. See [full covariance and model selection](experiments/README.md#full-covariance-and-model-selection) for bootstrap weighting and intervals.

### Emulator check

Run `matlab/emulated_imu.m` from `matlab/`. Set `source` at the top:

| `source` | Data | Needs |
| --- | --- | --- |
| `"recording"` | the board recording in `data/emulated_imu.mat` | MATLAB |
| `"sim"` | the same noise, simulated in MATLAB | MATLAB |
| `"board"` | a new 19 min recording from your board, saved to `file` | the board, flashed |

For `"board"`, set `file` to a new name and stop the monitor (the COM port has one owner). Reset the board just before, since the random walk grows from reset, and keep the PC awake, since sleep cuts the stream.

The experiment settings (sample rate, signal, noise processes, seed) are in `firmware/imu-emulator/nucleo-h755zi-q/CM7/App/SignalGen/signal_gen_config.h`. Change them, then flash again.

## Attitude filter

`matlab/mekf/` is a multiplicative EKF for attitude from gyro and accelerometer. Its state is the attitude error, the gyro bias, and one state per Gauss–Markov term, so it uses a GMWM noise profile as fitted. Run its tests from the repository root:

```sh
python -m unittest discover -s tools/tests
matlab -batch "assertSuccess(runtests({'matlab/tests','matlab/mekf/tests'}))"
```

The filter tests use MATLAB's `quaternion` class from Navigation Toolbox or Sensor Fusion and Tracking Toolbox. They check the filter against exact nonlinear propagation and finite differences. Monte Carlo runs on data simulated from the filter's own model check that its errors match its covariance. On the same data, a filter built from the datasheet's noise model must fail that check.

## Lecture

[presentation/wavelets-gmwm.pdf](presentation/wavelets-gmwm.pdf) is a lecture in Bulgarian on wavelet analysis and GMWM, for identifying the stochastic error model of a MEMS gyroscope.

## Code style

The pre-commit hook also runs `python experiments/run.py --check`. That blocks a commit when a recorded experiment's config or entry script has changed, an experiment README lacks its title or conclusion, or `RESULTS.md` needs rebuilding (see [experiments/README.md](experiments/README.md#before-committing)).

`.clang-format` applies to the hand-written code only (`CM7/App/`, `firmware/common/`, and the XIAO's `src/` and `include/`), so the CubeMX code stays as generated. With the hook on, a commit that stages unformatted files there is rejected, and the hook prints the command that fixes them. If clang-format is not on your PATH, point the hook at it with `git config hooks.clangFormat <path-to-clang-format>`.
