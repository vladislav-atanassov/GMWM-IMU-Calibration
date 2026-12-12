function model = gmwm_profile(p, types, fs)
% E10/E11 CSVs and E01/E10-E12 theory curves use sample coefficients in mdps.
white = types(1) == "WN";
walk = types(end) == "RW";
nGM = numel(types) - white - walk;
assert(all(types(1+white:end-walk) == "AR1") && numel(p) == numel(types) + nGM, ...
    "Expected WN, AR1 pairs, and RW in that order, with absent terms omitted");
gm = reshape(p(1+white:end-walk), 2, nGM);
phi = gm(1, :);
model.density = sqrt(2 * white * p(1) / fs);
model.tc = -1 ./ (fs * log(phi));
model.std = sqrt(gm(2,:) ./ (1 - phi.^2));
model.K = sqrt(walk * p(end) * fs);
end
