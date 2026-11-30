function h = hop(cfg, fs, n)
% The truth of one emulated run, a pad hold then a hop, and the readings an ideal BNO086 gives.
% Samples k = 1..n at t = (k-1)/fs from the start of the pad hold; the climb starts at cfg.pad_s.
% Navigation frame NED; body frame FRD with z along the vehicle axis, pointing to the tail. The
% BNO086's z points to the nose, so its axes are FRD's x, -y, -z.
% Thrust is the only force besides gravity, so the vehicle axis follows the specific force and
% its heading about that axis follows a roll programme. The upward acceleration is piecewise
% constant (cfg.flight_breaks_s, cfg.flight_up_accel_mps2) with cosine ramps, and a lateral
% acceleration of cfg.lateral_accel_mps2 turns over cfg.lateral_period_s.
% Returns t, p, v (NED [m, m/s]), R (3x3xn, body to NED), and for the interval ending at each
% sample the ideal gyro [rad/s] and accelerometer [m/s^2] in BNO086 axes. They are the readings
% that make the filter's own discretization exact: the mean rate over the interval, and the
% specific force that, rotated by the attitude at the interval's start, gives its velocity change.
g = 9.81;
dt = 1 / fs;
t = (0:n-1).' / fs;
sub = 16;
tf = (0:(n-1)*sub).' / (fs * sub);
af = accel_ned(tf - cfg.pad_s, cfg, g);
vf = cumtrapz(tf, af);
pf = cumtrapz(tf, vf);
h.t = t;
h.v = vf(1:sub:end, :);
h.p = pf(1:sub:end, :);
a = af(1:sub:end, :);
tau = t - cfg.pad_s;
w = cfg.ramp_s;
env = smooth_step(tau - w, w) .* (1 - smooth_step(tau - (cfg.flight_breaks_s(end) - w), w));
psi = deg2rad(cfg.heading_deg + cfg.roll_amplitude_deg * env .* sin(2 * pi * tau / cfg.roll_period_s));
h.R = zeros(3, 3, n);
for k = 1:n
    z = -(a(k, :).' - [0; 0; g]);
    z = z / norm(z);
    x = [cos(psi(k)); sin(psi(k)); 0];
    x = x - (x.' * z) * z;
    x = x / norm(x);
    h.R(:, :, k) = [x, cross(z, x), z];
end
gyro = zeros(n, 3);
accel = repmat([0, 0, -g], n, 1);
for k = 2:n
    gyro(k, :) = rotation_vector(h.R(:, :, k-1).' * h.R(:, :, k)).' / dt;
    accel(k, :) = (h.R(:, :, k-1).' * ((h.v(k, :) - h.v(k-1, :)).' / dt - [0; 0; g])).';
end
bno = [1, -1, -1];
h.gyro = gyro .* bno;
h.accel = accel .* bno;
end

function a = accel_ned(tau, cfg, g)
w = cfg.ramp_s;
b = cfg.flight_breaks_s;
up = zeros(size(tau));
for i = 1:numel(cfg.flight_up_accel_mps2)
    up = up + cfg.flight_up_accel_mps2(i) * (smooth_step(tau - b(i), w) - smooth_step(tau - b(i+1), w));
end
assert(all(up > -g), "The thrust must stay positive");
env = smooth_step(tau - w, w) .* (1 - smooth_step(tau - (b(end) - w), w));
phase = 2 * pi * tau / cfg.lateral_period_s;
a = [cfg.lateral_accel_mps2 * env .* sin(phase), cfg.lateral_accel_mps2 * env .* sin(phase + pi / 3), -up];
end

function s = smooth_step(x, w)
% 0 before -w/2, 1 after w/2, a half cosine between: symmetric, so a level change keeps its area
s = 0.5 * (1 - cos(pi * min(max((x + w / 2) / w, 0), 1)));
end

function r = rotation_vector(R)
v = [R(3, 2) - R(2, 3); R(1, 3) - R(3, 1); R(2, 1) - R(1, 2)] / 2;
s = norm(v);
theta = atan2(s, (trace(R) - 1) / 2);
if s > 1e-15
    r = v * (theta / s);
else
    r = v;
end
end
