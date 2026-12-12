function result = gmwm_select(nu2, tau, v, types, N, B, seed, workers)
% E10 consumes the same scores, but simulates from per-sample coefficients.
orders = cellfun(@(t) gmwm_start(nu2, tau, v, t), types, UniformOutput=false);
candidates = vertcat(orders{:});
result = select_gyro(nu2*1e-6, tau, v*1e-12, 1, N, candidates, B, seed, workers);
result.fits = arrayfun(@(m,w) gmwm_coefficients(m,w), result.models, candidates(:,2).', UniformOutput=false);
result.V = 1e12 * result.V; % mdps^4
end
