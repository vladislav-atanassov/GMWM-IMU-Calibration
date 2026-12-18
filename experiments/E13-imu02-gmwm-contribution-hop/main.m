% What the GMWM gyro model adds to the stm32_ekf INS EKF's accuracy on the emulated hop. E12's
% protocol (Stebler et al. 2014, Sec. VI) on every whole flight that fits between the seconds of
% imu_static_02's steady span that fail the motion screen, with no gyro model as a sixth variant.
% The full GMWM model is compared with each other variant run by run: the ratio of the two RMSEs
% with a bootstrap interval over runs, and the runs it wins. config.json fixes the primary
% comparisons before the run.
cfg = exp_config();
d = exp_data();
fs = d.fs;
assert(d.lost == 0 && fs == cfg.sample_rate_hz && mod(size(d.accel, 1), fs) == 0, ...
    "Expected contiguous whole seconds at the configured sample rate");

addpath(exp_path("matlab/mekf"));
addpath(exp_path("matlab/ins_ekf"));
sources = [exp_path("firmware/ins_ekf"), exp_path("external/stm32_ekf")];
fprintf("Filter sources: %s\n", strjoin(string(sources), ", "));

% Runs: as many whole flights as fit in each stretch between seconds that fail the screen
nRun = (cfg.pad_s + cfg.flight_breaks_s(end) + cfg.ramp_s) * fs;
assert(nRun == round(nRun), "A run must be a whole number of samples");
bins = reshape(d.accel, fs, [], 3);
motion = 1000 * sqrt(sum(var(bins, 0, 1), 3));
cut = [0, find(motion > cfg.motion_limit_mg), numel(motion) + 1];
starts = zeros(1, 0);
for i = 1:numel(cut) - 1
    fits = floor((cut(i+1) - cut(i) - 1) * fs / nRun);
    starts = [starts, cut(i) * fs + 1 + (0:fits-1) * nRun]; %#ok<AGROW>
end
nRuns = numel(starts);
runStart = d.t0 + (starts - 1) / fs;
pilot = runStart < 3600 * cfg.pilot_window_h(2) & runStart + nRun / fs > 3600 * cfg.pilot_window_h(1);
fprintf("%d of %d seconds fail the %.1f mg screen; %d runs of %.0f s, %d of them in E12's stretch\n", ...
    numel(cut) - 2, numel(motion), cfg.motion_limit_mg, nRuns, nRun / fs, nnz(pilot));

% Variants: the filter with patch 01 only, and with each of E11's models through patch 02
models = readtable(exp_path("experiments/E11-imu01-candidate-models-diagonal/out/models.csv"), TextType="string");
names = string(cfg.variants).';
nV = numel(names);
work = tempname;
mkdir(work);
defines = ["EKF_TILT_SD_DEG=" + cfg.initial_tilt_sd_deg, "EKF_YAW_SD_DEG=" + cfg.heading_sd_deg];
exes = strings(1, nV);
for i = 1:nV
    if names(i) == "no_gyro_model"
        exes(i) = ins_ekf.build("fixed", fullfile(work, names(i) + ".exe"), "", defines);
        fprintf("%-15s patch 01 only: isotropic gyro noise, no bias states\n", names(i));
        continue
    end
    prof = arrayfun(@(a) mekf.gyro_axis(models(models.model == names(i), :), a), ["x", "y", "z"]);
    modelDir = fullfile(work, names(i));
    mkdir(modelDir);
    ins_ekf.write_gyro_model(fullfile(modelDir, "gyro_model.h"), prof, fs, cfg.turn_on_bias_sd_dps);
    exes(i) = ins_ekf.build("gyro", fullfile(work, names(i) + ".exe"), modelDir, defines);
    fprintf("%-15s %s\n", names(i), strjoin(arrayfun(@(p, a) sprintf("%s: WN %.2f, GM %s, K %.3f", a, p.density, ...
        mat2str(round([p.tc; p.std].', 3)), p.K), prof, ["x", "y", "z"]), "; "));
end

% Fly every run through every variant
h = ins_ekf.hop(cfg, fs, nRun);
fprintf("Flight: pad %g s, climb %g s; apogee %.0f m, peak speed %.0f m/s, peak tilt %.1f deg\n", cfg.pad_s, ...
    cfg.flight_breaks_s(end), -min(h.p(:, 3)), max(vecnorm(h.v, 2, 2)), max(acosd(squeeze(h.R(3, 3, :)))));
quantities = ["horizontal_position_m", "vertical_position_m", "velocity_mps", "tilt_deg", "roll_deg"];
segments = ["flight", "outage_end"];
nQ = numel(quantities);
sse = zeros(nRuns, nV, nQ, 2);   % per run: sum of squared errors, of predicted variances,
pv = zeros(nRuns, nV, nQ, 2);    % of samples inside the 95% region, and the number of samples
inside = zeros(nRuns, nV, nQ, 2);
count = zeros(nRuns, nV, nQ, 2);
rng(cfg.seed);
for r = 1:nRuns
    seg = starts(r) + (0:nRun-1);
    % Each run's own mean is removed: the constant gyro error is the drawn turn-on bias, and the
    % accelerometer's is zero, since the filter has no accelerometer bias states to absorb it
    gyroErr = deg2rad(d.gyro(seg, :) - mean(d.gyro(seg, :), 1));
    accelErr = 9.81 * (d.accel(seg, :) - mean(d.accel(seg, :), 1));
    m = ins_ekf.messages(h, cfg, gyroErr, accelErr);
    for i = 1:nV
        s = ins_ekf.score(ins_ekf.replay(exes(i), m, cfg.state_every), h, cfg);
        if r == 1 && i == 1
            tau = s.tau(s.flight);
            sqTime = zeros(numel(tau), nV, nQ);
            pvTime = zeros(numel(tau), nV, nQ);
        end
        assert(isequal(s.tau(s.flight), tau), "Every run must sample the climb at the same times");
        for g = 1:2
            rows = s.flight;
            if g == 2
                rows = s.outage_end;
            end
            sse(r, i, :, g) = sum(s.sq(rows, :), 1);
            pv(r, i, :, g) = sum(s.var(rows, :), 1);
            inside(r, i, :, g) = sum(s.inside(rows, :), 1);
            count(r, i, :, g) = size(s.sq(rows, :), 1);
        end
        sqTime(:, i, :) = sqTime(:, i, :) + permute(s.sq(s.flight, :), [1 3 2]);
        pvTime(:, i, :) = pvTime(:, i, :) + permute(s.var(s.flight, :), [1 3 2]);
    end
    fprintf("run %2d/%d done\n", r, nRuns);
end

% Totals, and each run's own RMSE over the climb and error at the end of the outage
summary = table();
for i = 1:nV
    for qi = 1:nQ
        for g = 1:2
            n = sum(count(:, i, qi, g));
            summary = [summary; table("gyro", names(i), quantities(qi), segments(g), n, ...
                sqrt(sum(sse(:, i, qi, g)) / n), sqrt(sum(pv(:, i, qi, g)) / n), sum(inside(:, i, qi, g)) / n, ...
                'VariableNames', ["sensor", "variant", "quantity", "segment", "trials", "rmse", "predicted_sd", ...
                "coverage"])]; %#ok<AGROW>
        end
    end
end
exp_write("ins.csv", summary);
runRmse = sqrt(sse ./ count);
trials = table();
for i = 1:nV
    for r = 1:nRuns
        trials = [trials; table(repmat("gyro", nQ, 1), repmat(names(i), nQ, 1), repmat(r, nQ, 1), ...
            repmat(runStart(r), nQ, 1), quantities.', squeeze(runRmse(r, i, :, 1)), squeeze(runRmse(r, i, :, 2)), ...
            'VariableNames', ["sensor", "variant", "run", "run_start_s", "quantity", "flight_rmse", ...
            "outage_end_error"])]; %#ok<AGROW>
    end
end
exp_write("ins_trials.csv", trials);

% Paired comparisons. A resample draws runs with replacement and keeps each run's numbers from
% every variant together; the same resamples serve every comparison.
B = cfg.bootstrap_resamples;
alpha = 1 - cfg.confidence;
stream = RandStream("mt19937ar", Seed=cfg.seed);
subsets = ["all", "outside_pilot"];
members = {1:nRuns, find(~pilot)};
weights = cell(1, 2);
for k = 1:2
    idx = members{k}(randi(stream, numel(members{k}), numel(members{k}), B));
    weights{k} = full(sparse(idx(:), repelem(1:B, numel(members{k})).', 1, nRuns, B));
end
tested = find(names == cfg.tested);
paired = table();
for k = 1:2
    for b = setdiff(1:nV, tested, "stable")
        for qi = 1:nQ
            for g = 1:2
                [ratio, ci] = rmse_ratio(sse(:, tested, qi, g), count(:, tested, qi, g), sse(:, b, qi, g), ...
                    count(:, b, qi, g), members{k}, weights{k}, alpha);
                a = runRmse(members{k}, tested, qi, g);
                o = runRmse(members{k}, b, qi, g);
                paired = [paired; table("gyro", subsets(k), names(tested), names(b), quantities(qi), segments(g), ...
                    numel(members{k}), ratio, ci(1), ci(2), nnz(a < o), signtest(a, o), 'VariableNames', ...
                    ["sensor", "subset", "variant", "baseline", "quantity", "segment", "runs", "rmse_ratio", ...
                    "ci_low", "ci_high", "wins", "sign_test_p"])]; %#ok<AGROW>
            end
        end
    end
end
exp_write("ins_paired.csv", paired);

% Consistency: each variant's RMSE over its own predicted SD; 1 for a filter whose covariance
% holds its errors
consistency = table();
for i = 1:nV
    for qi = 1:nQ
        for g = 1:2
            [ratio, ci] = rmse_ratio(sse(:, i, qi, g), count(:, i, qi, g), pv(:, i, qi, g), count(:, i, qi, g), ...
                1:nRuns, weights{1}, alpha);
            consistency = [consistency; table("gyro", names(i), quantities(qi), segments(g), nRuns, ratio, ci(1), ...
                ci(2), 'VariableNames', ["sensor", "variant", "quantity", "segment", "runs", "rmse_to_sd", ...
                "ci_low", "ci_high"])]; %#ok<AGROW>
        end
    end
end
exp_write("ins_consistency.csv", consistency);

primary = paired(paired.subset == "all" & paired.quantity == cfg.primary_quantity & ...
    paired.segment == cfg.primary_segment, :);
for b = string(cfg.primary_baselines).'
    p = primary(primary.baseline == b, :);
    fprintf("Primary: %s RMSE %s %s against %s: x%.3f [%.3f, %.3f], %d of %d runs lower (sign test p = %.2g)\n", ...
        cfg.tested, cfg.primary_quantity, cfg.primary_segment, b, p.rmse_ratio, p.ci_low, p.ci_high, p.wins, ...
        p.runs, p.sign_test_p);
end
for i = 1:nV
    for qi = 1:nQ
        for g = 1:2
            row = summary(summary.variant == names(i) & summary.quantity == quantities(qi) & summary.segment == segments(g), :);
            fprintf("%-15s %-22s %-10s RMSE %10.4g  predicted SD %10.4g  95%% coverage %5.1f%%\n", names(i), ...
                quantities(qi), segments(g), row.rmse, row.predicted_sd, 100 * row.coverage);
        end
    end
end

% Figures
label = dictionary(["no_gyro_model", "datasheet", "allan_variance", "gmwm_0gm", "gmwm_1gm", "gmwm_2gm"], ...
    ["No gyro model", "Datasheet", "Allan variance", "GMWM WN + RW", "GMWM WN + GM + RW", "GMWM WN + 2 GM + RW"]);
qLabel = dictionary(quantities, ["Horizontal position", "Vertical position", "Velocity", "Tilt", "Roll about the vertical"]);
gLabel = dictionary(segments, ["over the climb", "at the end of the outage"]);
blue = "#257de0";
grey = [0.45 0.45 0.45];

% 1. Full GMWM's RMSE as a fraction of each other model's
shown = ["tilt_deg", "horizontal_position_m", "velocity_mps"];
others = names(setdiff(1:nV, tested, "stable"));
fig = figure("Visible", "off", "Position", [80 80 1500 640]);
tiles = tiledlayout(fig, 2, 3, "TileSpacing", "compact", "Padding", "compact");
for g = 1:2
    for c = 1:numel(shown)
        ax = nexttile;
        hold(ax, "on");
        rows = paired(paired.subset == "all" & paired.quantity == shown(c) & paired.segment == segments(g), :);
        [~, order] = ismember(others, rows.baseline);
        rows = rows(order, :);
        xline(ax, 1, Color=grey, LineWidth=1);
        y = (1:height(rows)).';
        plot(ax, [rows.ci_low, rows.ci_high].', [y, y].', "-", Color=blue, LineWidth=2);
        plot(ax, rows.rmse_ratio, y, "o", MarkerSize=8, MarkerFaceColor=blue, MarkerEdgeColor="white", LineWidth=1);
        if shown(c) == cfg.primary_quantity && segments(g) == cfg.primary_segment
            text(ax, rows.ci_high * 1.08, y, compose("%.2f", rows.rmse_ratio), FontSize=9, Color=[0.2 0.2 0.2]);
        end
        style(ax);
        set(ax, XScale="log", YDir="reverse", YLim=[0.4, height(rows) + 0.6], YTick=y, XLim=[0.05 2], ...
            XTick=[0.05 0.1 0.2 0.5 1 2]);
        ax.YTickLabel = label(others);
        if c > 1
            ax.YTickLabel = [];
        end
        name = qLabel(shown(c)) + " " + gLabel(segments(g));
        if shown(c) == cfg.primary_quantity && segments(g) == cfg.primary_segment
            name = name + " (primary)";
        end
        title(ax, name, FontWeight="normal");
        if g == 2
            xlabel(ax, "Full GMWM's RMSE ÷ the other model's (log scale)");
        end
    end
end
title(tiles, sprintf("E13 | Full GMWM (WN + 2 GM + RW) against each other gyro model in the same filter: " + ...
    "ratio of RMSEs, %d runs, %.0f%% bootstrap interval over runs", nRuns, 100 * cfg.confidence));
exp_figure(fig, "ins_gain");

% 2. Each variant's RMSE against its own predicted SD
fig = figure("Visible", "off", "Position", [80 80 1500 420]);
tiles = tiledlayout(fig, 1, 3, "TileSpacing", "compact", "Padding", "compact");
cases = [cfg.primary_quantity, "flight"; "horizontal_position_m", "outage_end"; "velocity_mps", "outage_end"];
for c = 1:height(cases)
    ax = nexttile;
    hold(ax, "on");
    rows = consistency(consistency.quantity == cases(c, 1) & consistency.segment == cases(c, 2), :);
    [~, order] = ismember(names, rows.variant);
    rows = rows(order, :);
    xline(ax, 1, Color=grey, LineWidth=1);
    y = (1:height(rows)).';
    plot(ax, [rows.ci_low, rows.ci_high].', [y, y].', "-", Color=blue, LineWidth=2);
    plot(ax, rows.rmse_to_sd, y, "o", MarkerSize=8, MarkerFaceColor=blue, MarkerEdgeColor="white", LineWidth=1);
    style(ax);
    set(ax, XScale="log", YDir="reverse", YLim=[0.4, height(rows) + 0.6], YTick=y, XLim=[0.3 30], XTick=[0.3 1 3 10 30]);
    ax.YTickLabel = label(names);
    if c > 1
        ax.YTickLabel = [];
    end
    title(ax, qLabel(cases(c, 1)) + " " + gLabel(cases(c, 2)), FontWeight="normal");
    xlabel(ax, "RMSE ÷ the filter's own predicted SD (log scale)");
end
title(tiles, sprintf("E13 | Does each filter know its own error? 1 = its covariance holds its errors; above 1 = " + ...
    "overconfident. %d runs, %.0f%% bootstrap interval", nRuns, 100 * cfg.confidence));
exp_figure(fig, "ins_consistency");

% 3. RMS over all runs through the climb: the error, and what each filter predicts it to be
traced = ["gmwm_2gm", "allan_variance", "datasheet"];
colors = ["#257de0", "#f47230", "#00b894"];
fig = figure("Visible", "off", "Position", [80 80 1500 470]);
tiles = tiledlayout(fig, 1, 3, "TileSpacing", "compact", "Padding", "compact");
for c = 1:numel(shown)
    ax = nexttile;
    hold(ax, "on");
    qi = find(quantities == shown(c));
    xregion(ax, cfg.gnss_outage_s(1), cfg.gnss_outage_s(2), FaceColor="#e4e4e4", DisplayName="GNSS outage");
    for t = 1:numel(traced)
        i = find(names == traced(t));
        err = sqrt(sqTime(:, i, qi) / nRuns);
        plot(ax, tau, err, "-", Color=colors(t), LineWidth=2, DisplayName=label(traced(t)));
        plot(ax, tau, sqrt(pvTime(:, i, qi) / nRuns), ":", Color=colors(t), LineWidth=1.5, HandleVisibility="off");
    end
    style(ax);
    xlim(ax, [0, cfg.flight_breaks_s(end)]);
    ylim(ax, [0, inf]);
    xlabel(ax, "Time since the climb started [s]");
    units = dictionary(quantities, ["m", "m", "m/s", "deg", "deg"]);
    ylabel(ax, qLabel(shown(c)) + " [" + units(shown(c)) + "]");
    if c == 1
        lg = legend(ax, Orientation="horizontal", Box="off");
        lg.Layout.Tile = "south";
    end
end
title(tiles, sprintf("E13 | RMS over %d runs through the climb: the actual error (solid) and the filter's own " + ...
    "predicted SD (dotted)", nRuns));
exp_figure(fig, "ins_climb");

function [ratio, ci] = rmse_ratio(sseA, nA, sseB, nB, runs, W, alpha)
% sqrt(sum sseA / sum nA) / sqrt(sum sseB / sum nB) over the runs, and its percentile bootstrap
% interval from the resample weights W (runs x resamples)
ratio = sqrt(sum(sseA(runs)) / sum(nA(runs))) / sqrt(sum(sseB(runs)) / sum(nB(runs)));
boot = sqrt((sseA.' * W) ./ (nA.' * W)) ./ sqrt((sseB.' * W) ./ (nB.' * W));
ci = quantile(boot, [alpha / 2, 1 - alpha / 2]);
end

function style(ax)
% Recessive axes and grid
grid(ax, "on");
ax.GridColor = [0.6 0.6 0.6];
ax.GridAlpha = 0.25;
ax.XColor = [0.3 0.3 0.3];
ax.YColor = [0.3 0.3 0.3];
ax.Box = "off";
ax.TickLength = [0 0];
end
