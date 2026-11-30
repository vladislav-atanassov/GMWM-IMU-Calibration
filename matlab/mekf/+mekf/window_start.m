function s = window_start(s, rereference)
% Start measuring the rotation the estimate accrues from now on (see window_error), keeping the
% attitude, its covariance, and the cross-covariance C that predict and correct carry forward.
% rereference true first zeroes heading's variance and covariances: heading feeds no other
% state, so no estimate changes, and the window's heading covariance stays resolvable in float.
if nargin > 1 && rereference
    Rnb = mekf.quat_rotm(s.q);
    v = Rnb(3, :).';
    T = eye(size(s.P));
    T(1:3, 1:3) = eye(3) - v * v.';
    s.P = T * s.P * T.';
end
s.window = struct("q", s.q, "P", s.P(1:3, 1:3), "C", s.P(:, 1:3));
end
