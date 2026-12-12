function nu2 = wv_theory(tau, types, p)
% Recorded scripts pass widths in samples and coefficients in mdps.
model = gmwm_profile(p, types, 1);
nu2 = 1e6 * gyro_wvar(model, tau, 1);
end
