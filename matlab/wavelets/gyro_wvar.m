function [nu2, parts] = gyro_wvar(model, tau, fs)
% Predicted Haar variance [dps^2] by term, with widths tau in samples.
parts = gyro_basis(tau, model.tc, fs) .* [model.density model.std model.K].^2;
nu2 = sum(parts, 2);
end
