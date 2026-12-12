function [p, loss] = gmwm_fit(nu2, tau, v, types, candidate)
% E01 and E11 use mdps and one sample as their time unit.
if nargin < 5
    candidate = gmwm_start(nu2, tau, v, types);
end
[model, loss] = fit_gyro_wvar(nu2*1e-6, tau, v*1e-12, 1, candidate(1), candidate(2));
p = gmwm_coefficients(model, candidate(2));
end
