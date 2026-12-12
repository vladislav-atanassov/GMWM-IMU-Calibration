function [model, loss, nu2, tau] = fit_gyro(rate, fs, nGM)
% Fit one stationary gyro axis [dps] sampled at fs [Hz], using diagonal weights.
% density [mdps/sqrt(Hz)], tc [s], std [mdps], K [mdps/sqrt(s)].
if nargin < 3
    nGM = 2;
end
assert(isvector(rate) && all(isfinite(rate)), "Expected one finite gyro axis");
[nu2, tau, v] = haar_wvar(rate);
[model, loss] = fit_gyro_wvar(nu2, tau, v, fs, nGM, true);
end
