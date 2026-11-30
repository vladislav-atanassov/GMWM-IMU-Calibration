function write_gyro_model(path, axes, fs, bias_sd_dps)
% Write gyro_model.h, the gyro error model firmware/ins_ekf/patches/02-gyro-model.patch
% compiles in, from one noise profile per body axis as mekf.gyro_axis gives it (density
% [mdps/sqrt(Hz)], K [mdps/sqrt(s)], Gauss-Markov tc [s] and std [mdps]) and the gyro's sample
% rate fs [Hz]. The white noise becomes the variance of one sample. The random walk and the
% Gauss-Markov terms stay in continuous form (increment variance per second, correlation time,
% stationary variance), so the filter discretizes them at its own step, whatever its timing.
% bias_sd_dps is the bias's standard deviation at start, which GMWM cannot give (the wavelet
% variance ignores a constant).
mdps = pi / 180e3;
R = zeros(1, 3);
rw = zeros(1, 3);
gmAxis = zeros(1, 0);
gmTc = zeros(1, 0);
gmVar = zeros(1, 0);
for a = 1:3
    R(a) = (axes(a).density * mdps)^2 * fs / 2;
    rw(a) = (axes(a).K * mdps)^2;
    for j = 1:numel(axes(a).tc)
        gmAxis(end+1) = a - 1; %#ok<AGROW>
        gmTc(end+1) = axes(a).tc(j); %#ok<AGROW>
        gmVar(end+1) = (axes(a).std(j) * mdps)^2; %#ok<AGROW>
    end
end
n = numel(gmTc);
if n == 0
    gmAxis = 0;
    gmTc = 1;
    gmVar = 0;
end
f = @(x) strjoin(compose("%.9ef", x), ", ");
fid = fopen(path, "w");
assert(fid > 0, "Cannot write %s", path);
fprintf(fid, "/* Written by matlab/ins_ekf/+ins_ekf/write_gyro_model.m; do not edit. */\n");
fprintf(fid, "#ifndef GYRO_MODEL_H\n#define GYRO_MODEL_H\n\n#define GYRO_N_GM %d\n", n);
fprintf(fid, "#define GYRO_MODEL_INIT {.R = {%s}, .rw = {%s}, .bias_var = %s, \\\n", f(R), f(rw), f((bias_sd_dps * pi / 180)^2));
fprintf(fid, "    .gm_axis = {%s}, .gm_tc = {%s}, .gm_var = {%s}}\n\n#endif\n", ...
    strjoin(compose("%d", gmAxis), ", "), f(gmTc), f(gmVar));
fclose(fid);
end
