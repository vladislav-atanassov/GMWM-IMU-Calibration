function [rot, cov] = window_error(s)
% The rotation the estimate accrued since window_start, as a rotation vector [rad] in the
% start's body frame, and the filter's covariance of its error. With q_true = q * Exp(dtheta)
% at both ends, the true accrued rotation is rot + dtheta_end - dtheta_start to first order in
% the errors and in rot, so the error rot - rot_true has covariance
%   P_end + P_start - C - C',  C = Cov(dtheta_end, dtheta_start).
w = s.window;
rot = mekf.quat_log(mekf.quat_mul(mekf.quat_conj(w.q), s.q));
C = w.C(1:3, :);
cov = s.P(1:3, 1:3) + w.P - C - C.';
end
