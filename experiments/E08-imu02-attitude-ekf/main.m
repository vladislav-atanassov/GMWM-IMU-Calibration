% Run one attitude EKF twice on the same samples, once with the GMWM gyro model and once with
% the datasheet's, and score the rotation each accrues between zero-rate references.
cfg = exp_config();
d = exp_data();
fs = d.fs;
assert(d.lost == 0 && fs == cfg.sample_rate_hz && mod(size(d.accel, 1), fs) == 0, ...
    "Expected contiguous whole seconds at the configured sample rate");
bins = reshape(d.accel, fs, [], 3);
peakMotionMg = max(1000 * sqrt(sum(var(bins, 0, 1), 3)));
assert(peakMotionMg <= cfg.motion_limit_mg, "Window failed the accelerometer motion screen");
fprintf("Window %s s, %.2f min, peak within-second acceleration RMS %.3f mg\n", ...
    d.window_s, size(d.accel, 1) / fs / 60, peakMotionMg);

addpath(exp_path("matlab/mekf"));
e01 = readtable(exp_path("experiments/E01-imu01-haar-gmwm/out/params.csv"), TextType="string");
e04 = readtable(exp_path("experiments/E04-imu01-full-gmwm/out/params.csv"), TextType="string");
gmwm = [mekf.gyro_axis(e01, "x"), mekf.gyro_axis(e04, "y"), mekf.gyro_axis(e04, "z")];
sheet = struct("density", cfg.datasheet_noise_mdps_sqrt_hz, "tc", [], "std", [], "K", 0);
models = struct("name", {"datasheet", "gmwm"}, "model", {mekf.gyro_model(repmat(sheet, 1, 3), fs), ...
                mekf.gyro_model(gmwm, fs)});
for m = models
    fprintf("%-9s gyro model: %d Gauss-Markov states, white noise %s mdps per sample, random walk %s mdps/sqrt(s)\n", ...
        m.name, numel(m.model.gm_axis), sprintf("%.1f ", sqrt(m.model.R) * 180e3 / pi), ...
        sprintf("%.3f ", sqrt(m.model.q_rw * fs) * 180e3 / pi));
end

gyro = deg2rad(d.gyro);
accelSd = cfg.accel_noise_ug_sqrt_hz * 1e-6 * sqrt(fs / 2); % g per sample
q0 = mekf.level(mean(d.accel(1:fs, :), 1));
attitudeSd = deg2rad([cfg.initial_tilt_sd_deg, cfg.initial_heading_sd_deg]);
nStartup = sample_count(cfg.startup_s, fs);
nUpdate = sample_count(cfg.update_s, fs);
N = size(gyro, 1);
axesNames = ["x", "y", "z"];
sensor = string(cfg.sensor);

summary = table();
trials = table();
for horizon = cfg.horizons_s(:).'
    nScore = sample_count(horizon, fs);
    period = nUpdate + nScore;
    n = floor((N - nStartup - 1) / period);
    assert(n >= 1, "No complete reference and scoring windows for this horizon");
    starts = nStartup + nUpdate + (0:n-1).' * period + 1;
    ends = starts + nScore;
    still = true(N, 1);
    for w = 1:n
        still(starts(w):ends(w) - 1) = false;
    end
    err = zeros(n, 3, 2);
    sd = zeros(n, 3, 2);
    for i = 1:2
        s = mekf.init(q0, models(i).model, attitudeSd, deg2rad(cfg.initial_bias_sd_dps));
        out = mekf.replay(s, gyro, d.accel, accelSd, still, starts, ends);
        err(:, :, i) = rad2deg(out.rot);
        sd(:, :, i) = rad2deg(sqrt([squeeze(out.cov(1, 1, :)), squeeze(out.cov(2, 2, :)), squeeze(out.cov(3, 3, :))]));
        nees = arrayfun(@(w) out.rot(w, :) * (out.cov(:, :, w) \ out.rot(w, :).'), 1:n);
        fprintf("%3g s, %-9s: mean NEES of the accrued rotation %.2f (3 if consistent); mean NIS accel %.2f (2), zero-rate %.2f (3)\n", ...
            horizon, models(i).name, mean(nees), out.nis_accel, out.nis_zero);
    end
    for a = 1:3
        e = squeeze(err(:, a, :));
        p = squeeze(sd(:, a, :));
        rmse = sqrt(mean(e.^2, 1));
        predicted = sqrt(mean(p.^2, 1));
        coverage = mean(abs(e) < 1.96 * p, 1);
        summary = [summary; table(sensor, axesNames(a), horizon, n, rmse(1), rmse(2), predicted(1), ...
            predicted(2), coverage(1), coverage(2), (rmse(1) - rmse(2)) / rmse(1), 'VariableNames', ...
            ["sensor", "axis", "horizon_s", "trials", "datasheet_rmse_deg", "gmwm_rmse_deg", ...
             "datasheet_sd_deg", "gmwm_sd_deg", "datasheet_coverage", "gmwm_coverage", "gmwm_reduction"])]; %#ok<AGROW>
        trials = [trials; table(repmat(sensor, n, 1), repmat(axesNames(a), n, 1), repmat(horizon, n, 1), ...
            d.t0 + (starts - 1) / fs, e(:, 1), e(:, 2), p(:, 1), p(:, 2), 'VariableNames', ...
            ["sensor", "axis", "horizon_s", "score_start_s", "datasheet_error_deg", "gmwm_error_deg", ...
             "datasheet_sd_deg", "gmwm_sd_deg"])]; %#ok<AGROW>
        fprintf("  %s: RMSE datasheet %.4f, GMWM %.4f deg; predicted SD %.4f, %.4f; 95%% coverage %.0f%%, %.0f%%\n", ...
            axesNames(a), rmse, predicted, 100 * coverage);
    end
end
exp_write("attitude.csv", summary);
exp_write("attitude_trials.csv", trials);

colors = ["#94613c", "#15798a"];
labels = ["Datasheet model", "GMWM model"];
fig = figure("Visible", "off", "Position", [80 80 1430 460]);
tiles = tiledlayout(fig, 1, 3, "TileSpacing", "compact", "Padding", "compact");
for a = 1:3
    nexttile;
    rows = summary(summary.axis == axesNames(a), :);
    loglog(rows.horizon_s, rows.datasheet_rmse_deg, "s-", Color=colors(1), LineWidth=1.5, DisplayName=labels(1) + ", RMSE");
    hold on;
    loglog(rows.horizon_s, rows.datasheet_sd_deg, "s:", Color=colors(1), DisplayName=labels(1) + ", predicted SD");
    loglog(rows.horizon_s, rows.gmwm_rmse_deg, "d-", Color=colors(2), LineWidth=1.7, DisplayName=labels(2) + ", RMSE");
    loglog(rows.horizon_s, rows.gmwm_sd_deg, "d:", Color=colors(2), DisplayName=labels(2) + ", predicted SD");
    grid on;
    title("rotation about body " + axesNames(a));
    xlabel("Time without reference [s]");
    ylabel("Accrued rotation [deg]");
    if a == 1
        legend(Location="northwest");
    end
end
title(tiles, "E08 | Attitude EKF on one screened window of imu_static_02", Interpreter="none");
exp_figure(fig, "attitude");

fig = figure("Visible", "off", "Position", [80 80 1430 460]);
tiles = tiledlayout(fig, 1, numel(cfg.horizons_s), "TileSpacing", "compact", "Padding", "compact");
for horizon = cfg.horizons_s(:).'
    nexttile;
    rows = trials(trials.axis == "z" & trials.horizon_s == horizon, :);
    t = (rows.score_start_s - d.t0) / 60;
    hold on;
    for i = 1:2
        e = rows.(models(i).name + "_error_deg");
        p = rows.(models(i).name + "_sd_deg");
        fill([t; flipud(t)], 1.96 * [p; -flipud(p)], 1, FaceColor=colors(i), FaceAlpha=0.15, EdgeColor="none", ...
             HandleVisibility="off");
        plot(t, e, ".-", Color=colors(i), MarkerSize=10, DisplayName=labels(i));
    end
    grid on;
    title(sprintf("%g s without reference", horizon));
    xlabel("Window start [min into the replay]");
    ylabel("Accrued rotation about z [deg]");
    if horizon == cfg.horizons_s(1)
        legend(Location="northwest");
    end
end
title(tiles, "E08 | Each window's accrued rotation about z, with the filter's 95% interval (shaded)");
exp_figure(fig, "attitude_trials");

function n = sample_count(seconds, fs)
n = seconds * fs;
assert(n >= 1 && n == round(n), "Each duration must contain a positive whole number of samples");
end
