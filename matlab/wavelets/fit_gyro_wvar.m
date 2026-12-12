function [model, loss] = fit_gyro_wvar(nu2, tau, V, fs, nGM, walk)
% Fit one axis from Haar variances [dps^2], widths [samples] and either
% the variances or full covariance of the estimates [dps^4].
assert(ismember(nGM, 0:2) && ismember(walk, 0:1), "Expected 0 to 2 GM terms and an optional walk");
assert(isfinite(fs) && fs > 0, "Expected a positive sample rate");
n = 1 + nGM + walk;
assert(numel(nu2) == numel(tau) && numel(tau) >= n + nGM, "Too few scales for this model");
if isvector(V)
    V = diag(V);
end
assert(issymmetric(V) && all(isfinite(V), "all"), "Expected a finite symmetric covariance");
L = chol(V, "lower");
y = L \ nu2(:);
scale = norm(y);
assert(isfinite(scale) && scale > 0, "Expected nonzero finite wavelet variance");
y = y / scale;

% Jointly fit squared amplitudes and log correlation times. Normalize
% each column so parameter units do not determine the optimizer step.
times = zeros(1, 0);
if nGM > 0
    upper = log(max(tau));
    starts = nchoosek(linspace(log(0.5), upper, 5), nGM);
    lb = [zeros(n, 1); repmat(log(-1/log(realmin)), nGM, 1)];
    ub = [inf(n, 1); repmat(upper, nGM, 1)];
    opts = optimoptions("lsqnonlin", "Display", "off", "FunctionTolerance", 1e-12, ...
        "StepTolerance", 1e-10, "OptimalityTolerance", 1e-10);
    best = inf;
    for i = 1:size(starts, 1)
        z0 = [ones(n, 1)/n; starts(i, :).'];
        [z, score] = lsqnonlin(@residual, z0, lb, ub, opts);
        if score < best
            best = score;
            times = sort(exp(z(n+1:end)).') / fs;
        end
    end
end

% Solve once at the chosen times to get exact zeros for absent terms.
[A, norms] = basis(times);
[w, err, ~, flag] = lsqnonneg(A, y, optimset("Display", "off", "TolX", 1e-12));
assert(flag > 0, "Gyro amplitude fit failed");
amplitudes = sqrt(w.' * scale ./ norms);
model.density = amplitudes(1);
model.tc = times;
model.std = amplitudes(2:1+nGM);
model.K = 0;
if walk
    model.K = amplitudes(end);
end
loss = err * scale^2;

    function r = residual(z)
        r = basis(exp(z(n+1:end)) / fs) * z(1:n) - y;
    end

    function [B, sizes] = basis(tc)
        B = gyro_basis(tau, tc, fs);
        B = L \ B(:, 1:n);
        sizes = vecnorm(B);
        B = B ./ sizes;
    end
end
