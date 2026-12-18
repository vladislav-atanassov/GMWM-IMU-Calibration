function tests = test_ins_ekf
% Checks of the hop emulation and scoring in +ins_ekf: the scorer against errors built by hand,
% the messages against the flight's timeline, and the patched filter on perfect sensors, where
% it must follow the emulated truth. The last test builds the filter, so it needs gcc, git and
% the external/stm32_ekf submodule.
% Run from the repository root: runtests("matlab/ins_ekf/tests")
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
here = fileparts(mfilename("fullpath"));
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(here, "..")));
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(here, "..", "..", "mekf")));
testCase.TestData.cfg = struct("pad_s", 20, "ramp_s", 2, "flight_breaks_s", [0 10 30 40 50 60 70], ...
    "flight_up_accel_mps2", [3 0 -4 -3 0 4], "lateral_accel_mps2", 0.5, "lateral_period_s", 50, ...
    "heading_deg", 30, "heading_sd_deg", 2, "initial_tilt_sd_deg", 1, "roll_amplitude_deg", 20, ...
    "roll_period_s", 60, "gnss_rate_hz", 5, "gnss_outage_s", [20 35], "gnss_position_sd_m", [1.5 3], ...
    "gnss_speed_sd_mps", 0.1, "turn_on_bias_sd_dps", 0.05);
end

function testScoreIsZeroOnTheTruth(testCase)
cfg = testCase.TestData.cfg;
h = ins_ekf.hop(cfg, 104, 104 * 92);
out = states_at(h, 1:52:numel(h.t), @(k) quat_of(h.R(:, :, k)));
s = ins_ekf.score(out, h, cfg);
verifyLessThan(testCase, max(s.sq, [], "all"), 1e-20);
verifyEqual(testCase, s.tau, h.t(1:52:end) - cfg.pad_s, AbsTol=1e-12);
verifyTrue(testCase, all(s.inside, "all"));
end

function testAttitudeErrorIsInNed(testCase)
% A body-frame rotation b of the estimate is an error R*b in NED: the first two components are
% tilt, the third roll about the vertical, in degrees.
cfg = testCase.TestData.cfg;
h = ins_ekf.hop(cfg, 104, 104 * 92);
b = deg2rad([0.3; -0.2; 0.5]);
ks = 1:52:numel(h.t);
out = states_at(h, ks, @(k) mekf.rotate(quat_of(h.R(:, :, k)), b));
s = ins_ekf.score(out, h, cfg);
for j = 1:numel(ks)
    n = rad2deg(h.R(:, :, ks(j)) * b);
    verifyEqual(testCase, s.sq(j, 4), n(1)^2 + n(2)^2, RelTol=1e-4);
    verifyEqual(testCase, s.signed(j, 5), n(3), RelTol=1e-4);
end
verifyEqual(testCase, s.sq(:, 1:3), zeros(numel(ks), 3), AbsTol=1e-20);
end

function testMessagesFollowTheTimeline(testCase)
cfg = testCase.TestData.cfg;
fs = 104;
h = ins_ekf.hop(cfg, fs, fs * 92);
rng(1);
m = ins_ekf.messages(h, cfg, zeros(numel(h.t), 3), zeros(numel(h.t), 3));
verifyEqual(testCase, m(1, 1:2), [0, h.t_us(fs)]);
verifyTrue(testCase, issorted(m(2:end, 2)));
gnss = m(m(:, 1) == 3, :);
tau = (gnss(:, 2) - h.t_us(1)) / 1e6 - cfg.pad_s;
verifyFalse(testCase, any(tau >= cfg.gnss_outage_s(1) & tau < cfg.gnss_outage_s(2)));
verifyEqual(testCase, numel(tau), numel(h.t(fs+1:end)) * cfg.gnss_rate_hz / fs - ...
    diff(cfg.gnss_outage_s) * cfg.gnss_rate_hz, AbsTol=2);
gyro = m(m(:, 1) == 2, :);
verifyEqual(testCase, gyro(:, 6), double(h.t(fs+1:end) - cfg.pad_s < -cfg.ramp_s));
end

function testFilterFollowsPerfectSensors(testCase)
% No sensor errors, no turn-on bias, the true heading and exact GNSS (reported as 1 cm and
% 1 mm/s): the patched filter with a gyro model must stay on the emulated truth through the pad,
% the climb and the outage. It does to 0.0011 deg in tilt, 0.033 deg in roll and 0.06 m.
cfg = testCase.TestData.cfg;
cfg.turn_on_bias_sd_dps = 0;
cfg.heading_sd_deg = 0;
cfg.gnss_position_sd_m = [0.01 0.01];
cfg.gnss_speed_sd_mps = 0.001;
fs = 104;
work = tempname;
mkdir(work);
testCase.addTeardown(@() rmdir(work, "s"));
sheet = struct("density", 5, "tc", [], "std", [], "K", 0);
ins_ekf.write_gyro_model(fullfile(work, "gyro_model.h"), repmat(sheet, 1, 3), fs, 0.05);
exe = ins_ekf.build("gyro", fullfile(work, "gyro.exe"), work, ["EKF_TILT_SD_DEG=1", "EKF_YAW_SD_DEG=2"]);
h = ins_ekf.hop(cfg, fs, fs * 92);
m = ins_ekf.messages(h, cfg, zeros(numel(h.t), 3), zeros(numel(h.t), 3));
gnss = m(:, 1) == 3;
t = (m(gnss, 2) - h.t_us(1)) / 1e6;
m(gnss, 3:8) = [interp1(h.t, h.p, t), interp1(h.t, h.v, t)];
s = ins_ekf.score(ins_ekf.replay(exe, m, 52), h, cfg);
verifyLessThan(testCase, sqrt(max(s.sq(:, 4))), 0.005);
verifyLessThan(testCase, max(abs(s.signed(:, 5))), 0.1);
verifyLessThan(testCase, sqrt(max(s.sq(:, 1))), 0.2);
verifyLessThan(testCase, sqrt(max(s.sq(:, 3))), 0.05);
end

function out = states_at(h, ks, attitude)
% Replay output holding the true position and velocity at samples ks, an attitude from
% attitude(k), and a small diagonal covariance
n = numel(ks);
out.t_us = h.t_us(ks);
out.kind = ones(n, 1);
out.X = zeros(n, 10);
out.P = repmat(1e-6 * eye(10), 1, 1, n);
for j = 1:n
    out.X(j, :) = [h.p(ks(j), :), h.v(ks(j), :), attitude(ks(j)).'];
end
end

function q = quat_of(R)
% The quaternion whose point rotation R(q) is R, as the filter's attitude
q = compact(quaternion(R, "rotmat", "point")).';
q = q * sign(q(1));
end
