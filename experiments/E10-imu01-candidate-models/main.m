% The candidate gyro error models of Stebler et al. (2014) and Zhao & Zhao (2023), fitted on one
% static log, and Stebler's check of each: simulate series from it and compare their wavelet
% variance with the log's.
%   - GMWM, nested as Stebler's Models 1-3: white noise and a random walk with no, one and two
%     Gauss-Markov terms, fitted with E04's full-covariance Haar GMWM.
%   - The Allan-variance model, read off the same log the conventional way (IEEE Std 952-1997,
%     Annex C; El-Sheimy et al. 2008), as Zhao & Zhao's baseline.
%   - The datasheet's white noise, as E05-E09's baseline.
% E12 flies all of them through the same filter on a held-out log.
cfg = exp_config();
d = exp_data();
assert(d.lost == 0, "Blocks were lost in the window, and the samples run straight across gaps");
addpath(exp_path("matlab/wavelets"));
fs = d.fs;
x = 1000 * d.gyro; % mdps
N = size(x, 1);
J = floor(log2(N)) - 2;
fprintf("%s, %s s: %d samples at %g Hz, %d scales up to %.0f s\n", d.dataset, d.window_s, N, fs, J, 2^J / fs);
if cfg.workers > 0 && isempty(gcp("nocreate"))
    parpool("Processes", cfg.workers);
end

gmwmTypes = {["WN", "RW"], ["WN", "AR1", "RW"], ["WN", "AR1", "AR1", "RW"]};
names = ["gmwm_0gm", "gmwm_1gm", "gmwm_2gm", "allan_variance", "datasheet"];
labels = ["GMWM, WN + RW", "GMWM, WN + GM + RW", "GMWM, WN + 2 GM + RW", "Allan variance, WN + GM + RW", ...
          "Datasheet, WN"];
axesNames = ["x", "y", "z"];
models = table();
wic = table();
check = table();
colors = ["#b0b0b0", "#7b4fa8", "#15798a", "#c0392b", "#94613c"];
fig = figure("Visible", "off", "Position", [80 80 1600 520]);
tiles = tiledlayout(fig, 1, 3, "TileSpacing", "compact", "Padding", "compact");
for a = 1:3
    timer = tic;
    [nu2, tau, v] = haar_wvar(x(:, a), J);
    eta = 2 * nu2.^2 ./ v; % chi-squared degrees of freedom of each estimate
    lo = eta .* nu2 ./ chi2inv(0.975, eta);
    hi = eta .* nu2 ./ chi2inv(0.025, eta);

    % GMWM: every nested model fitted with one full covariance of the wavelet variances, from the
    % largest model's bootstrap, as E04 does; WIC ranks them
    selected = gmwm_select(nu2, tau, v, gmwmTypes, N, cfg.bootstrap, cfg.seed + a - 1, cfg.workers);
    fits = [selected.fits, {[], []}];
    types = [gmwmTypes, {[], []}];
    [types{4}, fits{4}, av] = allan_model(nu2, tau, fs);
    types{5} = "WN";
    fits{5} = (cfg.datasheet_noise_mdps_sqrt_hz)^2 * fs / 2; % one-sided density D: per-sample variance D^2 fs / 2
    fprintf("%s: Allan-variance reading: white noise over %d scales, minimum at %.3g s (%.3g mdps^2), random walk over %d scales\n", ...
        axesNames(a), av.white_scales, av.min_scale_s, av.min_nu2, av.walk_scales);

    nexttile;
    hold on;
    errorbar(tau / fs, nu2, nu2 - lo, hi - nu2, "ko", MarkerFaceColor="k", MarkerSize=4, DisplayName="Log, 95% interval");
    for m = 1:numel(names)
        P = gmwm_physical(fits{m}, types{m}, fs);
        models = [models; table(repmat("gyro", height(P), 1), repmat(axesNames(a), height(P), 1), ...
            repmat(names(m), height(P), 1), P.term, P.parameter, P.value, P.unit, 'VariableNames', ...
            ["sensor", "axis", "model", "term", "parameter", "value", "unit"])]; %#ok<AGROW>

        % Stebler's check: simulate series as long as the log from the model, and see whether the
        % log's wavelet variance lies within their spread
        sims = zeros(J, cfg.simulations);
        t = types{m}; p = fits{m};
        parfor (s = 1:cfg.simulations, cfg.workers)
            stream = RandStream("mrg32k3a", "Seed", cfg.seed);
            stream.Substream = 100 * a + 10 * m + s;
            sims(:, s) = haar_wvar(simulate(t, p, N, stream), J);
        end
        band = [min(sims, [], 2), max(sims, [], 2)];
        inside = nu2 >= band(:, 1) & nu2 <= band(:, 2);
        theory = wv_theory(tau, t, p);
        within = theory >= lo & theory <= hi;
        check = [check; table("gyro", axesNames(a), names(m), "fit", J, nnz(inside), nnz(within), ...
            max(abs(log10(theory ./ nu2))), 'VariableNames', ["sensor", "axis", "model", "data", "scales", ...
            "inside_simulations", "model_inside_ci", "max_log10_ratio"])]; %#ok<AGROW>
        fill([tau; flipud(tau)] / fs, [band(:, 1); flipud(band(:, 2))], 1, FaceColor=colors(m), FaceAlpha=0.15, ...
            EdgeColor="none", HandleVisibility="off");
        plot(tau / fs, theory, "-", Color=colors(m), LineWidth=1.4, DisplayName=labels(m));
        fprintf("  %-15s log inside its 20 simulations at %2d of %d scales, model inside the log's 95%% interval at %2d\n", ...
            names(m), nnz(inside), J, nnz(within));
    end
    set(gca, "XScale", "log", "YScale", "log");
    grid on;
    xlabel("Scale [s]");
    ylabel("Haar wavelet variance [mdps^2]");
    title("gyro " + axesNames(a));
    if a == 1
        legend(Location="southwest");
    end

    [~, order] = sort(selected.wic);
    delta = selected.wic - min(selected.wic);
    wic = [wic; table(repmat("gyro", 3, 1), repmat(axesNames(a), 3, 1), ...
        arrayfun(@(k) strjoin(replace(gmwmTypes{k}, "AR1", "GM"), " + "), order.'), selected.loss(order).', ...
        selected.optimism(order).', selected.wic(order).', delta(order).', selected.deltaSE(order).', ...
        'VariableNames', ["sensor", "axis", "model", "objective", "optimism", "wic", "delta_wic", "delta_mc_se"])]; %#ok<AGROW>
    fprintf("%s done in %.0f s\n", axesNames(a), toc(timer));
end
title(tiles, "E10 | Candidate gyro models on imu_static_01: model wavelet variance (lines) and the spread of 20 series simulated from each (shaded)", ...
    Interpreter="none");
exp_write("models.csv", models);
exp_write("wv_check.csv", check);
exp_write("wic.csv", wic);
exp_figure(fig, "gyro_models");

function [types, p, info] = allan_model(nu2, tau, fs)
% The Allan-variance model, read the conventional way, in the Haar wavelet variance (half the
% Allan variance; its slopes are twice the Allan deviation's):
%   - white noise from the scales before the minimum whose slope is -1 (Allan deviation -1/2),
%   - a random walk from the scales after it whose slope is +1 (Allan deviation +1/2),
%   - bias instability, the flat floor at the minimum, as the first-order Gauss-Markov process
%     whose own wavelet variance peaks at the minimum's scale with the minimum's height, the
%     usual way to carry it in a Kalman filter.
% Returns the model in wv_theory's per-sample parameters, so it converts like the GMWM fits.
slope = gradient(log(nu2), log(tau));
[nmin, imin] = min(nu2);
white = find((1:numel(tau)).' < imin & abs(slope + 1) < 0.2);
walk = find((1:numel(tau)).' > imin & abs(slope - 1) < 0.2);
assert(~isempty(white), "No white-noise region in the Allan curve");
sigma2 = exp(mean(log(nu2(white) .* tau(white))));                                   % WN: nu2 = sigma2 / tau
gamma2 = 0;
if ~isempty(walk)
    gamma2 = exp(mean(log(12 * tau(walk) .* nu2(walk) ./ (tau(walk).^2 + 2))));       % RW: nu2 = gamma2 (tau^2 + 2) / (12 tau)
end
peakAt = @(tc) fminbnd(@(lt) -wv_theory(exp(lt), "AR1", [exp(-1 / tc), 1]), log(tc / 20), log(tc * 20));
tc = exp(fminbnd(@(lt) (peakAt(exp(lt)) - log(tau(imin)))^2, log(tau(imin) / 50), log(tau(imin))));
phi = exp(-1 / tc);
v2 = nmin / wv_theory(tau(imin), "AR1", [phi, 1]);
types = ["WN", "AR1", "RW"];
p = [sigma2, phi, v2, gamma2];
info = struct("white_scales", numel(white), "walk_scales", numel(walk), "min_scale_s", tau(imin) / fs, "min_nu2", nmin);
end

function x = simulate(types, p, N, stream)
% One series of N samples from the model in wv_theory's per-sample parameters
x = zeros(N, 1);
k = 1;
for type = types
    switch type
        case "WN"
            x = x + sqrt(p(k)) * randn(stream, N, 1);
        case "RW"
            x = x + sqrt(p(k)) * cumsum(randn(stream, N, 1));
        case "AR1"
            phi = p(k); v2 = p(k + 1);
            start = sqrt(v2 / (1 - phi^2)) * randn(stream);
            x = x + filter(sqrt(v2), [1, -phi], randn(stream, N, 1), phi * start);
            k = k + 1;
    end
    k = k + 1;
end
end
