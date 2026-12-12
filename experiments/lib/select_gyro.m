function [result, radius] = select_gyro(nu2, tau, v, fs, N, candidates, B, seed, workers)
% WIC for one axis. Each candidate is [number of GM terms, include walk].
% The last one supplies the pilot. Use the same simulations for every fit.
J = numel(tau);
assert(B > J, "The bootstrap needs more replicates than wavelet scales");
fit = @(y, V, k) fit_gyro_wvar(y, tau, V, fs, candidates(k,1), candidates(k,2));
count = size(candidates, 1);
pilot = fit(nu2, v, count);
if workers > 0 && isempty(gcp("nocreate"))
    parpool("Processes", workers);
end
boot = zeros(J, B);
parfor (b = 1:B, workers)
    stream = RandStream("mrg32k3a", "Seed", seed);
    stream.Substream = b;
    boot(:, b) = haar_wvar(simulate_gyro(pilot, fs, N, stream), J);
end
V = cov(boot.');
L = chol(V, "lower");
observed = L \ (boot - mean(boot, 2));
penalty = zeros(B, count);
models = repmat(pilot, 1, count);
loss = zeros(1, count);
for i = 1:count
    [models(i), loss(i)] = fit(nu2, V, i);
    predicted = zeros(size(boot));
    parfor (b = 1:B, workers)
        model = fit(boot(:, b), V, i);
        predicted(:, b) = gyro_wvar(model, tau, fs);
    end
    fitted = L \ (predicted - mean(predicted, 2));
    % Twice the trace of the empirical/fitted cross-covariance after whitening.
    penalty(:, i) = (2 * B / (B - 1)) * sum(observed .* fitted, 1).';
end
result.V = V;
result.models = models;
result.loss = loss;
result.optimism = mean(penalty, 1);
result.wic = loss + result.optimism;
[~, result.best] = min(result.wic);
result.deltaSE = std(penalty - penalty(:, result.best), 0, 1) / sqrt(B);
if nargout > 1
    radius = intervals(models(result.best), tau, fs, L);
end
end

function radius = intervals(model, tau, fs, L)
% 95% Wald half-widths in log units, ordered density, (tc, std) pairs, K.
% Only correlation times need numerical derivatives.
[~, parts] = gyro_wvar(model, tau, fs);
step = 1e-4;
lo = model;
hi = model;
lo.tc = model.tc * exp(-step);
hi.tc = model.tc * exp(step);
[~, low] = gyro_wvar(lo, tau, fs);
[~, high] = gyro_wvar(hi, tau, fs);
A = zeros(numel(tau), 2 + 2*numel(model.tc));
A(:, [1:2:end end]) = 2 * parts;
A(:, 2:2:end-1) = (high(:, 2:end-1) - low(:, 2:end-1)) / (2 * step);

% Exclude absent terms and times pinned to the fit bounds.
active = any(A, 1);
times = model.tc * fs;
active(2:2:end-1) = model.std > 0 & times > -1/log(10*realmin) & times < (1-1e-6)*max(tau);
radius = nan(size(A, 2), 1);
[~, S, Q] = svd(L \ A(:, active), "econ");
s = diag(S);
if isempty(s) || numel(s) < nnz(active) || s(end) <= sqrt(eps) * s(1)
    warning("Rank deficient wavelet model. Skipping intervals.");
    return;
end
radius(active) = sqrt(2)*erfcinv(0.05) * vecnorm(Q ./ s.', 2, 2);
end
