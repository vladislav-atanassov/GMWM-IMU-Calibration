function [s, nis, H] = update_accel(s, accel, sd)
% Correct the attitude with one accelerometer sample, as the direction of gravity: with no
% acceleration it reads +1 g along navigation z. sd is the noise standard deviation of each
% axis per sample, in the same unit as accel. The direction's predicted value is
%   v = R(q)' e_z,  and v_true = Exp(-dtheta) v = v + skew(v) dtheta to first order,
% so H = [skew(v) 0]. The innovation along v is second order, so nis has two degrees of freedom.
f = accel(:);
l = norm(f);
Rnb = mekf.quat_rotm(s.q);
v = Rnb(3, :).';
H = [mekf.skew(v), zeros(3, 3 + numel(s.g))];
[s, nis] = mekf.correct(s, f / l - v, H, (sd / l)^2 * eye(3));
end
