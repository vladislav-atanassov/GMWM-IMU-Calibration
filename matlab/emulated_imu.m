% Step 1: check that GMWM recovers the IMU noise model set in
% signal_gen_config.h. Run from matlab/. Pick the data with source:
%   "recording"  fit the board recording in file
%   "sim"        simulate the same noise here; no board needed
%   "board"      record 19 min from your board into a new file, then fit it

source = "recording";
file   = "../data/emulated_imu.mat";
port   = "COM4"; % for "board"

addpath("wavelets");
fs   = 1000;
secs = 1124; % 3 h of 104 Hz IMU samples, replayed at 1 kHz

% As set in signal_gen_config.h, in DAC codes: white noise std, GM 1 tc [s] and std,
% GM 2 tc [s] and std, random walk step
injected = [256, 0.37, 16, 8.3, 15, 0.07];

switch source
    case "recording"
        load(file, "clean", "noisy", "fs", "injected"); % the settings it was recorded with
    case "sim"
        rng(1);
        % One DAC code represents one mdps. The ADC reports 16 counts per code.
        truth = struct("density", injected(1)*sqrt(2/fs), "tc", injected([2 4]), ...
            "std", injected([3 5]), "K", injected(6)*sqrt(fs));
        noisy = 16 * round(2048 + 1000 * simulate_gyro(truth, fs, secs*fs));
        clean = [];
    case "board"
        assert(~isfile(file), "%s exists: set file to a new name", file);
        data = record_imu(port, secs);
        assert(isfield(data, "noisy") && ~data.lost, "Expected contiguous emulator packets");
        clean = data.clean;
        noisy = data.noisy;
        save(file, "clean", "noisy", "fs", "injected");
end

% Fit in dps, with 16 ADC counts per mdps.
[model, ~, nu2, tau] = fit_gyro(noisy / 16000, fs);
estimated = [model.density*sqrt(fs/2), model.tc(1), model.std(1), ...
             model.tc(2), model.std(2), model.K/sqrt(fs)];

names = ["white noise std", "GM 1 tc [s]", "GM 1 std", "GM 2 tc [s]", "GM 2 std", "random walk step"];
fprintf("%-17s %9s %9s %8s\n", "DAC codes", "injected", "estimated", "error");
for k = 1:6
    fprintf("%-17s %9.3g %9.3g %+7.1f%%\n", names(k), injected(k), estimated(k), 100 * (estimated(k) / injected(k) - 1));
end

figure;
hold on;
t2 = 2.^(1:0.05:numel(tau))'; % model curves between the scales too
[total, parts] = gyro_wvar(model, t2, fs);
colororder([0.47 0.67 0.19; 0.93 0.69 0.13; 0.30 0.75 0.93; 0.85 0.35 0.75]);
curves = plot(t2, parts, "--", "LineWidth", 1.2);
set(curves, {"DisplayName"}, {"white noise"; "Gauss-Markov 1"; "Gauss-Markov 2"; "random walk"});
plot(t2, total, "Color", [0 0.45 0.74], "LineWidth", 2, "DisplayName", "GMWM fit");
plot(tau, nu2, "o", "Color", [0.85 0.33 0.10], "MarkerFaceColor", [0.85 0.33 0.10], "DisplayName", "noisy channel");
if ~isempty(clean)
    plot(tau, haar_wvar(clean / 16000), "o-", "Color", [0.65 0.65 0.65], "DisplayName", "clean channel: the DAC and ADC alone");
end
set(gca, "XScale", "log", "YScale", "log");
grid on;
legend("Location", "southwest");
xlabel("\tau [samples]");
ylabel("\nu^2 [dps^2]");
title("Emulated static IMU (" + source + "): wavelet variance and GMWM fit");
