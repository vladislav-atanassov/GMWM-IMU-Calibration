function out = replay(s, gyro, accel, accel_sd, still, starts, ends, rereference)
% Run the filter s over a recording, gyro N x 3 [rad/s] and accel N x 3 [any unit, noise
% standard deviation accel_sd per axis and sample]. still(k) marks samples known to have no
% rotation, which update with update_zero_rate and hold the attitude. Window w measures the
% rotation the estimate accrues from sample starts(w) to sample ends(w): it starts before the
% updates at starts(w) and ends after the prediction into ends(w), before its updates, so
% it covers ends(w) - starts(w) sample periods and none of the updates at ends(w).
% rereference (default false) is passed to window_start.
% Every sample updates with the accelerometer, then predicts with the gyro. Returns:
%   rot       W x 3 accrued rotation vector of each window [rad], start body frame
%   cov       3 x 3 x W filter covariance of its error (window_error)
%   nis_accel mean normalized innovation squared of the accelerometer updates (2 dof)
%   nis_zero  mean of the zero-rate updates' (3 dof)
%   s         the filter after the last sample
N = size(gyro, 1);
W = numel(starts);
assert(numel(ends) == W && all(ends > starts) && all(starts(2:end) >= ends(1:end-1)), ...
    "Windows must be ordered and must not overlap");
isStart = false(N, 1); isStart(starts) = true;
isEnd = false(N, 1); isEnd(ends) = true;
rot = zeros(W, 3);
cov = zeros(3, 3, W);
nisAccel = 0;
nisZero = 0;
w = 0;
for k = 1:N
    if isEnd(k)
        w = w + 1;
        [r, c] = window_error(s);
        rot(w, :) = r.';
        cov(:, :, w) = c;
        s.window = [];
    end
    if isStart(k)
        s = window_start(s, nargin > 7 && rereference);
    end
    if still(k)
        [s, nis] = mekf.update_zero_rate(s, gyro(k, :));
        nisZero = nisZero + nis;
    end
    [s, nis] = mekf.update_accel(s, accel(k, :), accel_sd);
    nisAccel = nisAccel + nis;
    s = mekf.predict(s, gyro(k, :), still(k));
end
assert(w == W, "A window ends after the last sample");
out = struct("rot", rot, "cov", cov, "nis_accel", nisAccel / N, ...
             "nis_zero", nisZero / max(1, nnz(still)), "s", s);
end

function s = window_start(s, rereference)
% Start measuring the rotation the estimate accrues from now on (see window_error), keeping the
% attitude, its covariance, and the cross-covariance C that predict and correct carry forward.
% rereference true first zeroes heading's variance and covariances: heading feeds no other
% state, so no estimate changes, and the window's heading covariance stays resolvable in float.
if rereference
    Rnb = mekf.quat_rotm(s.q);
    v = Rnb(3, :).';
    T = eye(size(s.P));
    T(1:3, 1:3) = eye(3) - v * v.';
    s.P = T * s.P * T.';
end
s.window = struct("q", s.q, "P", s.P(1:3, 1:3), "C", s.P(:, 1:3));
end

function [rot, cov] = window_error(s)
% The rotation the estimate accrued since window_start, as a rotation vector [rad] in the
% start's body frame, and the filter's covariance of its error. With q_true = q * Exp(dtheta)
% at both ends, the true accrued rotation is rot + dtheta_end - dtheta_start to first order in
% the errors and in rot, so the error rot - rot_true has covariance
%   P_end + P_start - C - C',  C = Cov(dtheta_end, dtheta_start).
w = s.window;
rot = mekf.relative_rotation(w.q, s.q);
C = w.C(1:3, :);
cov = s.P(1:3, 1:3) + w.P - C - C.';
end
