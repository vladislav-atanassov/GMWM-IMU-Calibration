function [s, Phi, Q] = predict(s, gyro, still)
% Propagate the filter over one sample period with the gyro sample gyro [rad/s], which reads
%   gyro = w + b + E g + n,  n white with variance R,
% and is held over the period. The error state then advances as
%   dtheta(k+1) = Exp(-phi) dtheta(k) - dt Jr(phi) (db + E dg + n),  phi = (gyro - b - E g) dt
%   db(k+1)     = db(k) + random walk increment
%   dg(k+1)     = gm_phi .* dg(k) + AR(1) innovation
% with Jr the right Jacobian of SO(3), so Phi and Q are exact to first order in the error.
% With still true the body is known not to rotate (a zero-rate reference): the attitude holds
% and the sample is left to update_zero_rate. Returns the transition Phi and noise Q it used.
m = s.model;
dt = s.dt;
n = numel(s.b) + 3 + numel(s.g);
g = 7:n;
Phi = eye(n);
Q = zeros(n);
if ~still
    phi = (gyro(:) - s.b - m.E * s.g) * dt;
    s.q = mekf.quat_mul(s.q, mekf.quat_exp(phi));
    s.q = s.q / norm(s.q);
    J = mekf.so3_jr(phi);
    Phi(1:3, 1:3) = mekf.quat_rotm(mekf.quat_exp(-phi));
    Phi(1:3, 4:6) = -dt * J;
    Phi(1:3, g) = -dt * J * m.E;
    Q(1:3, 1:3) = dt^2 * J * diag(m.R) * J.';
end
Phi(g, g) = diag(m.gm_phi);
Q(4:6, 4:6) = diag(m.q_rw);
Q(g, g) = diag(m.gm_var .* (1 - m.gm_phi.^2));
s.g = m.gm_phi .* s.g;
s.P = Phi * s.P * Phi.' + Q;
s.P = (s.P + s.P.') / 2;
if ~isempty(s.window)
    s.window.C = Phi * s.window.C;
end
end
