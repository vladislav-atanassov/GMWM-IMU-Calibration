function [s, nis] = correct(s, r, H, R)
% Kalman update of the error state with the residual r = z - h(estimate), its Jacobian H and
% noise covariance R, then fold the estimated error into the estimate and reset it to zero.
% Returns the normalized innovation squared r' S^-1 r.
P = s.P;
PHt = P * H.';
S = H * PHt + R;
K = PHt / S;
dx = K * r;
nis = r.' * (S \ r);
IKH = eye(size(P)) - K * H;
P = IKH * P * IKH.' + K * R * K.'; % Joseph form

% Fold in: q_true = q * Exp(dtheta), so the new estimate is q * Exp(dtheta_hat), and the attitude
% covariance turns with the frame by Exp(-dtheta_hat), which keeps heading unobservable. The
% first-order reset I - skew(dtheta_hat)/2 does not, and makes the filter overconfident in heading.
dth = dx(1:3);
s.q = mekf.quat_mul(s.q, mekf.quat_exp(dth));
s.q = s.q / norm(s.q);
s.b = s.b + dx(4:6);
s.g = s.g + dx(7:end);
G = eye(size(P));
G(1:3, 1:3) = mekf.quat_rotm(mekf.quat_exp(-dth));
s.P = G * P * G.';
s.P = (s.P + s.P.') / 2;
if ~isempty(s.window)
    s.window.C = G * (IKH * s.window.C);
end
end
