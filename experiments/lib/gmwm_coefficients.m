function p = gmwm_coefficients(model, walk)
% E01/E10/E11 store [phi, innovation variance] per GM.
% Here the profile uses samples for time and mdps for rate.
phi = exp(-1 ./ model.tc);
gm = [phi; model.std.^2 .* (1 - phi.^2)];
p = [model.density^2/2, gm(:).'];
if walk
    p(end+1) = model.K^2;
end
end
