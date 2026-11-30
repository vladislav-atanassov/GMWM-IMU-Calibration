function [s, nis] = update_zero_rate(s, gyro)
% Correct with a gyro sample [rad/s] taken while the body is known not to rotate: it then reads
% only its errors, b + E g + n, so H = [0 I E] and the noise is the white noise R. Pair it with
% predict(s, gyro, true) for the same sample, which holds the attitude.
m = s.model;
H = [zeros(3), eye(3), m.E];
[s, nis] = mekf.correct(s, gyro(:) - s.b - m.E * s.g, H, diag(m.R));
end
