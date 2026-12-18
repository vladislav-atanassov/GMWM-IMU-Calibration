function m = messages(h, cfg, gyroErr, accelErr)
% The replay messages (see ins_ekf.replay) of one run of the flight h from ins_ekf.hop: its
% ideal readings plus the sensor errors gyroErr [rad/s] and accelErr [m/s^2] (n x 3, BNO086
% axes), and GNSS position and velocity at cfg.gnss_rate_hz with white noise and an outage.
% It draws, from the global random stream and in this order, a turn-on gyro bias with
% cfg.turn_on_bias_sd_dps per axis, the yaw input's error with cfg.heading_sd_deg, and the GNSS
% noise. The first row starts the filter: it levels on the first second's accelerometer mean
% and starts its clock at that second's end. Gyro samples carry the zero-rate flag until one
% ramp before the climb.
fs = h.fs;
n = numel(h.t);
gyro = h.gyro + gyroErr + deg2rad(cfg.turn_on_bias_sd_dps) * randn(1, 3);
accel = h.accel + accelErr;
yaw = deg2rad(cfg.heading_deg + cfg.heading_sd_deg * randn);

still = h.t - cfg.pad_s < -cfg.ramp_s;
k = (fs+1:n).';
tg = (0:1/cfg.gnss_rate_hz:h.t(end)).' + 0.5 / fs; % half a sample off, so no tie with the IMU
tauG = tg - cfg.pad_s;
tg = tg(tg > h.t(fs) & tg < h.t(end) & ~(tauG >= cfg.gnss_outage_s(1) & tauG < cfg.gnss_outage_s(2)));
truthG = [interp1(h.t, h.p, tg), interp1(h.t, h.v, tg)];
sdP = cfg.gnss_position_sd_m;
sdV = cfg.gnss_speed_sd_mps;
noise = [sdP(1) * randn(numel(tg), 2), sdP(2) * randn(numel(tg), 1), sdV * randn(numel(tg), 3)];

% A gyro sample is held for the prediction its accelerometer sample triggers, so it goes first
m = sortrows([2 * ones(numel(k), 1), h.t_us(k) - 1, gyro(k, :), still(k), zeros(numel(k), 5);
              ones(numel(k), 1), h.t_us(k), accel(k, :), zeros(numel(k), 6);
              3 * ones(numel(tg), 1), round(tg * 1e6) + h.t_us(1), truthG + noise, ...
              repmat([sdP(1), sdP(2), sdV], numel(tg), 1)], 2);
m = [0, h.t_us(fs), yaw, mean(accel(1:fs, :), 1), 1, zeros(1, 4); m];
end
