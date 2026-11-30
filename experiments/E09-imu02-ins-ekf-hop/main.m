% Run the EKF of external/stm32_ekf, compiled from its own C, on an emulated pad hold and hop:
% ideal BNO086 readings plus the real gyro and accelerometer errors of a static log, and GNSS
% with an outage. Four variants on the same messages: the filter as it is, with fixes, and with
% the gyro error model integrated by the GMWM procedure, from the datasheet and from GMWM.
cfg = exp_config();
d = exp_data();
fs = d.fs;
assert(d.lost == 0 && fs == cfg.sample_rate_hz && mod(size(d.accel, 1), fs) == 0, ...
    "Expected contiguous whole seconds at the configured sample rate");
bins = reshape(d.accel, fs, [], 3);
peakMotionMg = max(1000 * sqrt(sum(var(bins, 0, 1), 3)));
assert(peakMotionMg <= cfg.motion_limit_mg, "Window failed the accelerometer motion screen");

addpath(exp_path("matlab/mekf"));
addpath(exp_path("matlab/ins_ekf"));
sources = [exp_path("firmware/ins_ekf"), exp_path("external/stm32_ekf")];
fprintf("Filter sources: %s\n", strjoin(string(sources), ", "));

% Gyro models: GMWM as E08 uses it (E01's x, E04's y and z fits, on imu_static_01), and the datasheet
e01 = readtable(exp_path("experiments/E01-imu01-haar-gmwm/out/params.csv"), TextType="string");
e04 = readtable(exp_path("experiments/E04-imu01-full-gmwm/out/params.csv"), TextType="string");
gmwmAxes = [mekf.gyro_axis(e01, "x"), mekf.gyro_axis(e04, "y"), mekf.gyro_axis(e04, "z")];
sheet = struct("density", cfg.datasheet_noise_mdps_sqrt_hz, "tc", [], "std", [], "K", 0);
work = tempname;
mkdir(work);
variants = struct("name", {"original", "fixed", "datasheet", "gmwm"}, "exe", "", "fixedClock", {0, 1, 1, 1});
defines = ["EKF_TILT_SD_DEG=" + cfg.initial_tilt_sd_deg, "EKF_YAW_SD_DEG=" + cfg.heading_sd_deg];
variants(1).exe = ins_ekf.build("original", fullfile(work, "original.exe"));
variants(2).exe = ins_ekf.build("fixed", fullfile(work, "fixed.exe"), "", defines);
models = {repmat(sheet, 1, 3), gmwmAxes};
for i = 1:2
    modelDir = fullfile(work, variants(2+i).name);
    mkdir(modelDir);
    ins_ekf.write_gyro_model(fullfile(modelDir, "gyro_model.h"), models{i}, fs, cfg.turn_on_bias_sd_dps);
    variants(2+i).exe = ins_ekf.build("gyro", fullfile(work, variants(2+i).name + ".exe"), modelDir, defines);
end

% One trajectory; each run adds the errors of its own stretch of the log
flightEnd = cfg.flight_breaks_s(end);
nRun = (cfg.pad_s + flightEnd + cfg.ramp_s) * fs;
assert(nRun == round(nRun), "A run must be a whole number of samples");
nRuns = floor(size(d.gyro, 1) / nRun);
h = ins_ekf.hop(cfg, fs, nRun);
tau = h.t - cfg.pad_s;
still = tau < -cfg.ramp_s; % zero-rate references end one ramp before the climb starts
fprintf("%d runs of %.0f s: pad %g s, flight %g s; apogee %.0f m, peak speed %.0f m/s, peak tilt %.1f deg\n", ...
    nRuns, nRun / fs, cfg.pad_s, flightEnd, -min(h.p(:, 3)), max(vecnorm(h.v, 2, 2)), ...
    max(acosd(squeeze(h.R(3, 3, :)))));
gyroErr = deg2rad(d.gyro - mean(d.gyro, 1)); % the constant part, with Earth's rate, comes from turn_on_bias_sd_dps
accelErr = 9.81 * (d.accel - mean(d.accel, 1));
tUs = round(h.t * 1e6) + 2e6; % microseconds since boot, as the firmware stamps them
level = 1:fs; % the first second levels the filter, as its compute_NED does
k = (fs+1:nRun).';
tg = (0:1/cfg.gnss_rate_hz:h.t(end)).' + 0.5 / fs;
tauG = tg - cfg.pad_s;
tg = tg(tg > h.t(fs) & tg < h.t(end) & ~(tauG >= cfg.gnss_outage_s(1) & tauG < cfg.gnss_outage_s(2)));
truthG = [interp1(h.t, h.p, tg), interp1(h.t, h.v, tg)];
sdP = cfg.gnss_position_sd_m;
sdV = cfg.gnss_speed_sd_mps;

quantities = ["horizontal_position_m", "vertical_position_m", "velocity_mps", "tilt_deg", "roll_deg"];
dof = [2, 1, 3, 2, 1];
limit = chi2inv(0.95, dof);
segments = ["flight", "outage_end"];
nV = numel(variants);
nQ = numel(quantities);
sumSq = zeros(nV, nQ, 2);
sumTrace = zeros(nV, nQ, 2);
inside = zeros(nV, nQ, 2);
count = zeros(nV, nQ, 2);
trials = table();
example = cell(nV, 1);
rng(cfg.seed);
for r = 1:nRuns
    seg = (r - 1) * nRun + (1:nRun);
    gyro = h.gyro + gyroErr(seg, :) + deg2rad(cfg.turn_on_bias_sd_dps) * randn(1, 3);
    accel = h.accel + accelErr(seg, :);
    yaw = deg2rad(cfg.heading_deg + cfg.heading_sd_deg * randn);
    noise = [sdP(1) * randn(numel(tg), 2), sdP(2) * randn(numel(tg), 1), sdV * randn(numel(tg), 3)];
    msgs = sortrows([2 * ones(numel(k), 1), tUs(k) - 1, gyro(k, :), still(k), zeros(numel(k), 5);
                     ones(numel(k), 1), tUs(k), accel(k, :), zeros(numel(k), 6);
                     3 * ones(numel(tg), 1), round(tg * 1e6) + 2e6, truthG + noise, ...
                     repmat([sdP(1), sdP(2), sdV], numel(tg), 1)], 2);
    for i = 1:nV
        start = [0, tUs(fs), yaw, mean(accel(level, :), 1), variants(i).fixedClock, zeros(1, 4)];
        out = ins_ekf.replay(variants(i).exe, [start; msgs], cfg.state_every);
        rows = find(out.kind == 1);
        ks = round((out.t_us(rows) - 2e6) * fs / 1e6) + 1;
        flight = find(tau(ks) >= 0 & tau(ks) <= flightEnd).';
        outEnd = find(tau(ks) <= cfg.gnss_outage_s(2), 1, "last");
        runSq = zeros(1, nQ);
        endErr = zeros(1, nQ);
        series = nan(numel(flight), 1 + 2 * nQ);
        for j = unique([flight, outEnd])
            [e, C] = row_errors(out.X(rows(j), :), out.P(:, :, rows(j)), h.p(ks(j), :), h.v(ks(j), :), h.R(:, :, ks(j)));
            for qi = 1:nQ
                sq = e{qi}.' * e{qi};
                tr = trace(C{qi});
                nees = Inf;
                if all(isfinite(C{qi}), "all") && rcond(C{qi}) > 1e-12
                    nees = e{qi}.' * (C{qi} \ e{qi});
                end
                if ismember(j, flight)
                    sumSq(i, qi, 1) = sumSq(i, qi, 1) + sq;
                    sumTrace(i, qi, 1) = sumTrace(i, qi, 1) + tr;
                    inside(i, qi, 1) = inside(i, qi, 1) + (nees < limit(qi));
                    count(i, qi, 1) = count(i, qi, 1) + 1;
                    runSq(qi) = runSq(qi) + sq;
                    val = sqrt(sq);
                    if dof(qi) == 1
                        val = e{qi};
                    end
                    series(flight == j, [1, 2 * qi, 2 * qi + 1]) = [tau(ks(j)), val, sqrt(tr)];
                end
                if j == outEnd
                    sumSq(i, qi, 2) = sumSq(i, qi, 2) + sq;
                    sumTrace(i, qi, 2) = sumTrace(i, qi, 2) + tr;
                    inside(i, qi, 2) = inside(i, qi, 2) + (nees < limit(qi));
                    count(i, qi, 2) = count(i, qi, 2) + 1;
                    endErr(qi) = sqrt(sq);
                end
            end
        end
        trials = [trials; table(repmat("gyro", nQ, 1), repmat(string(variants(i).name), nQ, 1), repmat(r, nQ, 1), ...
            repmat(d.t0 + (seg(1) - 1) / fs, nQ, 1), quantities.', sqrt(runSq.' / numel(flight)), endErr.', ...
            'VariableNames', ["sensor", "variant", "run", "run_start_s", "quantity", "flight_rmse", ...
            "outage_end_error"])]; %#ok<AGROW>
        if r == 1
            example{i} = series;
        end
    end
    fprintf("run %2d/%d done\n", r, nRuns);
end

summary = table();
for i = 1:nV
    for qi = 1:nQ
        for s = 1:2
            n = count(i, qi, s);
            summary = [summary; table("gyro", string(variants(i).name), quantities(qi), segments(s), n, ...
                sqrt(sumSq(i, qi, s) / n), sqrt(sumTrace(i, qi, s) / n), inside(i, qi, s) / n, 'VariableNames', ...
                ["sensor", "variant", "quantity", "segment", "trials", "rmse", "predicted_sd", "coverage"])]; %#ok<AGROW>
            fprintf("%-9s %-22s %-10s RMSE %10.4g  predicted SD %10.4g  95%% coverage %5.1f%%\n", variants(i).name, ...
                quantities(qi), segments(s), summary.rmse(end), summary.predicted_sd(end), 100 * summary.coverage(end));
        end
    end
end
exp_write("ins.csv", summary);
exp_write("ins_trials.csv", trials);

% One run through the flight, the three variants that work in BNO086 axes
colors = ["#94613c", "#15798a", "#7b4fa8"];
shown = 2:4;
panels = [5, 4, 1];
labels = ["Roll about the vehicle axis [deg]", "Tilt [deg]", "Horizontal position [m]"];
fig = figure("Visible", "off", "Position", [80 80 1500 470]);
tiles = tiledlayout(fig, 1, 3, "TileSpacing", "compact", "Padding", "compact");
for p = 1:3
    nexttile;
    hold on;
    xregion(cfg.gnss_outage_s(1), cfg.gnss_outage_s(2), FaceColor="#d0d0d0", DisplayName="GNSS outage");
    for c = 1:numel(shown)
        s = example{shown(c)};
        qi = panels(p);
        plot(s(:, 1), s(:, 2 * qi), "-", Color=colors(c), LineWidth=1.3, DisplayName=variants(shown(c)).name + " error");
        plot(s(:, 1), 1.96 * s(:, 2 * qi + 1), ":", Color=colors(c), DisplayName=variants(shown(c)).name + " 95% bound");
        if dof(qi) == 1
            plot(s(:, 1), -1.96 * s(:, 2 * qi + 1), ":", Color=colors(c), HandleVisibility="off");
        end
    end
    grid on;
    xlabel("Time since the climb started [s]");
    ylabel(labels(p));
    if p == 1
        legend(Location="northwest");
    end
end
title(tiles, "E09 | The INS EKF through run 1 (signed for one-dimensional errors, magnitudes otherwise)");
exp_figure(fig, "ins");

function [e, C] = row_errors(X, P, p, v, R)
% Errors of one filter state against the truth, and the filter's covariance of each, as
% horizontal and vertical position, velocity, tilt and roll about the vertical (NED). The
% attitude error is the rotation from the true to the estimated attitude, in the body frame
% first: q_est = q_true * dq, dq = [1; dtheta/2], so dtheta = 2 Xi(q)' (q_est - q_true).
q = X(7:10).' / norm(X(7:10));
qt = quat_from_rotm(R);
dq = quat_mul([qt(1); -qt(2:4)], q);
dtheta = R * (2 * sign(dq(1)) * dq(2:4));
Xi = [-q(2) -q(3) -q(4); q(1) -q(4) q(3); q(4) q(1) -q(2); -q(3) q(2) q(1)];
Ptheta = (180 / pi)^2 * R * (4 * (Xi.' * P(7:10, 7:10) * Xi)) * R.';
e = {X(1:2).' - p(1:2).', X(3) - p(3), X(4:6).' - v.', rad2deg(dtheta(1:2)), rad2deg(dtheta(3))};
C = {P(1:2, 1:2), P(3, 3), P(4:6, 4:6), Ptheta(1:2, 1:2), Ptheta(3, 3)};
end

function q = quat_from_rotm(R)
% Unit quaternion [w; x; y; z] of a rotation matrix, the Hamilton convention R = R(q)
t = trace(R);
if t > 0
    s = 2 * sqrt(1 + t);
    q = [s / 4; (R(3, 2) - R(2, 3)) / s; (R(1, 3) - R(3, 1)) / s; (R(2, 1) - R(1, 2)) / s];
else
    [~, i] = max(diag(R));
    j = mod(i, 3) + 1;
    k = mod(i + 1, 3) + 1;
    s = 2 * sqrt(1 + R(i, i) - R(j, j) - R(k, k));
    q = zeros(4, 1);
    q(1) = (R(k, j) - R(j, k)) / s;
    q(i + 1) = s / 4;
    q(j + 1) = (R(j, i) + R(i, j)) / s;
    q(k + 1) = (R(k, i) + R(i, k)) / s;
end
q = q / norm(q);
end

function r = quat_mul(a, b)
r = [a(1) * b(1) - a(2:4).' * b(2:4); a(1) * b(2:4) + b(1) * a(2:4) + cross(a(2:4), b(2:4))];
end
