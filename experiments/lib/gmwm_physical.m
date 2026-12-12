function [P, model] = gmwm_physical(p, types, fs)
% E10/E11 pass sample coefficients to the CSV writer.
model = gmwm_profile(p, types, fs);
P = gyro_parameters(model, types(end) == "RW");
end
