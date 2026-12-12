function exp_gyro_wic()
% Full covariance, WIC and physical parameter intervals, as in E03/E04.
cfg = exp_config();
d = exp_data();
assert(d.lost == 0 && string(cfg.sensor) == "gyro", "Expected a contiguous gyro recording");
order = repelem(0:cfg.max_gm_terms, 2).';
walk = repmat([false; true], cfg.max_gm_terms+1, 1);
labels = ["WN"; "WN + GM"; "WN + GM + GM"];
labels = labels(order + 1);
labels(walk) = labels(walk) + " + RW";

fig = figure("Position", [80 80 1500 520]);
tiledlayout(1, 3);
names = ["x" "y" "z"];
rows = repmat(struct(), 1, numel(names));
for a = 1:3
    timer = tic;
    [nu2, tau, v] = haar_wvar(d.gyro(:, a));
    [result, radius] = select_gyro(nu2, tau, v, d.fs, d.samples, [order walk], cfg.bootstrap, cfg.seed+a-1, cfg.workers);
    best = result.best;
    model = result.models(best);
    rows(a).params = gyro_parameters(model, walk(best), radius);
    scores = table(labels, result.loss.', result.optimism.', result.wic.', ...
        result.wic.' - result.wic(best), result.deltaSE.', 'VariableNames', ...
        ["model" "objective" "optimism" "wic" "delta_wic" "delta_mc_se"]);
    rows(a).wic = sortrows(scores, "wic");
    rows(a).fit = table(result.loss(best), numel(tau), toc(timer), ...
        'VariableNames', ["objective" "scales" "seconds"]);
    eta = 2 * nu2.^2 ./ v;
    nu2 = 1e6 * nu2; % Convert dps^2 to mdps^2 for CSVs and plots.
    lo = eta .* nu2 ./ chi2inv(0.975, eta);
    hi = eta .* nu2 ./ chi2inv(0.025, eta);
    t = tau / d.fs;
    predicted = 1e6 * gyro_wvar(model, tau, d.fs);
    rows(a).wv = table(t, nu2, lo, hi, predicted, ...
        'VariableNames', ["scale_s" "nu2" "ci_low" "ci_high" "nu2_model"]);
    [t1, t2] = ndgrid(t);
    rows(a).wv_cov = table(t1(:), t2(:), 1e12 * result.V(:), 'VariableNames', ["scale_s" "scale2_s" "covariance"]);

    nexttile;
    loglog(t, predicted, "LineWidth", 1.6);
    hold on;
    errorbar(t, nu2, nu2-lo, hi-nu2, "ko");
    grid on;
    xlabel("Scale [s]");
    ylabel("Haar variance [mdps^2]");
    title("g" + names(a) + " | " + labels(best));
end
% Every CSV has the same two leading columns.
for file = ["params" "wv" "fit" "wic" "wv_cov"]
    tables = {rows.(file)};
    T = vertcat(tables{:});
    sensor = repmat("gyro", height(T), 1);
    axis = repelem(names.', cellfun(@height, tables));
    exp_write(file + ".csv", addvars(T, sensor, axis, Before=1));
end
exp_figure(fig, "gyro_wv");
end
