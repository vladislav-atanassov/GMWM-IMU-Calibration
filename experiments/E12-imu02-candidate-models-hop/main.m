% Stebler et al. (2014), Section VI, with E11's candidate gyro models: emulate the hop, add the real
% errors of a static log that none of the models was fitted on, run the same navigation filter
% once per model, and judge each by its actual error and by whether its own 95% region holds it.
% The filter is the stm32_ekf INS EKF with patches 01 and 02 (E09), so the models differ in nothing
% but gyro_model.h. Also checks each model against the held-out log's wavelet variance.
cfg = exp_config();
d = exp_data();
fs = d.fs;
assert(d.lost == 0 && fs == cfg.sample_rate_hz && mod(size(d.accel, 1), fs) == 0, ...
    "Expected contiguous whole seconds at the configured sample rate");
bins = reshape(d.accel, fs, [], 3);
peakMotionMg = max(1000 * sqrt(sum(var(bins, 0, 1), 3)));
assert(peakMotionMg <= cfg.motion_limit_mg, "Window failed the accelerometer motion screen");

addpath(exp_path("matlab/wavelets"));
addpath(exp_path("matlab/ins_ekf"));
sources = [exp_path("firmware/ins_ekf"), exp_path("external/stm32_ekf")];
fprintf("Filter sources: %s\n", strjoin(string(sources), ", "));

% E11's models, fitted on imu_static_01
models = readtable(exp_path("experiments/E11-imu01-candidate-models-diagonal/out/models.csv"), TextType="string");
names = ["datasheet", "allan_variance", "gmwm_0gm", "gmwm_1gm", "gmwm_2gm"];
labels = ["Datasheet", "Allan variance", "GMWM, WN + RW", "GMWM, WN + GM + RW", "GMWM, WN + 2 GM + RW"];
axesNames = ["x", "y", "z"];
work = tempname;
mkdir(work);
defines = ["EKF_TILT_SD_DEG=" + cfg.initial_tilt_sd_deg, "EKF_YAW_SD_DEG=" + cfg.heading_sd_deg];
variants = struct("name", cellstr(names), "exe", "");
profiles = cell(1, numel(names));
for i = 1:numel(names)
    profiles{i} = arrayfun(@(a) axis_profile(models, names(i), axesNames(a)), 1:3);
    modelDir = fullfile(work, names(i));
    mkdir(modelDir);
    ins_ekf.write_gyro_model(fullfile(modelDir, "gyro_model.h"), profiles{i}, fs, cfg.turn_on_bias_sd_dps);
    variants(i).exe = ins_ekf.build("gyro", fullfile(work, names(i) + ".exe"), modelDir, defines);
    fprintf("%-15s %s\n", names(i), strjoin(arrayfun(@(a) sprintf("%s: WN %.2f, GM %s, K %.3f", axesNames(a), ...
        profiles{i}(a).density, mat2str(round([profiles{i}(a).tc; profiles{i}(a).std].', 3)), profiles{i}(a).K), 1:3), "; "));
end

% Each model's wavelet variance against this log's, which it was not fitted on
x = 1000 * d.gyro;
J = floor(log2(size(x, 1))) - 2;
check = table();
for a = 1:3
    [nu2, tau, v] = haar_wvar(x(:, a), J);
    eta = 2 * nu2.^2 ./ v;
    lo = eta .* nu2 ./ chi2inv(0.975, eta);
    hi = eta .* nu2 ./ chi2inv(0.025, eta);
    for i = 1:numel(names)
        [types, p] = per_sample(profiles{i}(a), fs);
        theory = wv_theory(tau, types, p);
        check = [check; table("gyro", axesNames(a), names(i), "held_out", J, NaN, nnz(theory >= lo & theory <= hi), ...
            max(abs(log10(theory ./ nu2))), 'VariableNames', ["sensor", "axis", "model", "data", "scales", ...
            "inside_simulations", "model_inside_ci", "max_log10_ratio"])]; %#ok<AGROW>
    end
end
exp_write("wv_check.csv", check);

% One trajectory; each run adds the errors of its own stretch of the log (as E09)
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
tUs = round(h.t * 1e6) + 2e6;
level = 1:fs;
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
        start = [0, tUs(fs), yaw, mean(accel(level, :), 1), 1, zeros(1, 4)];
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
            fprintf("%-15s %-22s %-10s RMSE %10.4g  predicted SD %10.4g  95%% coverage %5.1f%%\n", variants(i).name, ...
                quantities(qi), segments(s), summary.rmse(end), summary.predicted_sd(end), 100 * summary.coverage(end));
        end
    end
end
exp_write("ins.csv", summary);
exp_write("ins_trials.csv", trials);

% One run through the flight, every model
colors = ["#94613c", "#c0392b", "#b0b0b0", "#7b4fa8", "#15798a"];
panels = [5, 4, 1];
ylabels = ["Roll about the vehicle axis [deg]", "Tilt [deg]", "Horizontal position [m]"];
fig = figure("Visible", "off", "Position", [80 80 1500 470]);
tiles = tiledlayout(fig, 1, 3, "TileSpacing", "compact", "Padding", "compact");
for p = 1:3
    nexttile;
    hold on;
    xregion(cfg.gnss_outage_s(1), cfg.gnss_outage_s(2), FaceColor="#d0d0d0", DisplayName="GNSS outage");
    for i = 1:nV
        s = example{i};
        qi = panels(p);
        plot(s(:, 1), s(:, 2 * qi), "-", Color=colors(i), LineWidth=1.3, DisplayName=labels(i) + " error");
        plot(s(:, 1), 1.96 * s(:, 2 * qi + 1), ":", Color=colors(i), DisplayName=labels(i) + " 95% bound");
        if dof(qi) == 1
            plot(s(:, 1), -1.96 * s(:, 2 * qi + 1), ":", Color=colors(i), HandleVisibility="off");
        end
    end
    grid on;
    xlabel("Time since the climb started [s]");
    ylabel(ylabels(p));
    if p == 1
        legend(Location="northwest", NumColumns=2);
    end
end
title(tiles, "E12 | The same EKF with each gyro model, through run 1 (signed for one-dimensional errors, magnitudes otherwise)");
exp_figure(fig, "ins");

function prof = axis_profile(models, name, axisName)
% One axis of one model as mekf.gyro_axis returns it: white noise density, Gauss-Markov terms
% (fastest first) and random walk, from E11's models.csv; a missing term is zero
rows = models(models.model == name & models.axis == axisName, :);
assert(~isempty(rows), "E11 has no %s model for gyro %s", name, axisName);
value = @(term, parameter) rows.value(rows.term == term & rows.parameter == parameter);
prof.density = sum(value("WN", "density"));
prof.K = sum(value("RW", "K"));
terms = unique(rows.term(startsWith(rows.term, "GM")));
prof.tc = arrayfun(@(t) value(t, "tc"), terms).';
prof.std = arrayfun(@(t) value(t, "std"), terms).';
end

function [types, p] = per_sample(prof, fs)
% The profile back in wv_theory's per-sample parameters
types = "WN";
p = prof.density^2 * fs / 2;
for j = 1:numel(prof.tc)
    phi = exp(-1 / (fs * prof.tc(j)));
    types(end+1) = "AR1"; %#ok<AGROW>
    p = [p, phi, prof.std(j)^2 * (1 - phi^2)]; %#ok<AGROW>
end
types(end+1) = "RW";
p(end+1) = prof.K^2 / fs;
end

function [e, C] = row_errors(X, P, p, v, R)
% As E09: errors of one filter state against the truth and the filter's covariance of each, as
% horizontal and vertical position, velocity, tilt and roll about the vertical (NED)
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
