function s = score(out, h, cfg)
% The errors of the states a replay (ins_ekf.replay) wrote after its predictions, against the
% truth of the flight h (ins_ekf.hop), and the filter's own covariance of each. Quantities, in
% NED: horizontal position [m], vertical position [m], velocity [m/s], tilt (the horizontal
% components of the attitude error) [deg], and roll about the vertical [deg]. Returns, one row
% per state sample:
%   tau      time since the climb started [s]
%   sq       squared error, one column per quantity (its squared norm for a vector)
%   var      the filter's variance of it (the trace of its covariance)
%   inside   whether the error lies inside the filter's 95% region (chi-squared on its dimensions)
%   signed   the error for one-dimensional quantities, its norm otherwise
% and flight (rows in the climb), outage_end (the last row before GNSS returns), quantities and
% dof (each quantity's dimensions).
s.quantities = ["horizontal_position_m", "vertical_position_m", "velocity_mps", "tilt_deg", "roll_deg"];
s.dof = [2, 1, 3, 2, 1];
limit = chi2inv(0.95, s.dof);

rows = find(out.kind == 1);
ks = round((out.t_us(rows) - h.t_us(1)) * h.fs / 1e6) + 1;
s.tau = h.t(ks) - cfg.pad_s;
s.flight = s.tau >= 0 & s.tau <= cfg.flight_breaks_s(end);
s.outage_end = find(s.tau <= cfg.gnss_outage_s(2), 1, "last");

nS = numel(rows);
nQ = numel(s.quantities);
s.sq = zeros(nS, nQ);
s.var = zeros(nS, nQ);
s.inside = false(nS, nQ);
s.signed = zeros(nS, nQ);
for j = 1:nS
    k = ks(j);
    [e, C] = errors(out.X(rows(j), :), out.P(:, :, rows(j)), h.p(k, :), h.v(k, :), h.R(:, :, k));
    for qi = 1:nQ
        s.sq(j, qi) = e{qi}.' * e{qi};
        s.var(j, qi) = trace(C{qi});
        nees = Inf;
        if all(isfinite(C{qi}), "all") && rcond(C{qi}) > 1e-12
            nees = e{qi}.' * (C{qi} \ e{qi});
        end
        s.inside(j, qi) = nees < limit(qi);
        s.signed(j, qi) = sqrt(s.sq(j, qi));
        if s.dof(qi) == 1
            s.signed(j, qi) = e{qi};
        end
    end
end
end

function [e, C] = errors(X, P, p, v, R)
% One state against the truth. The attitude error is the rotation from the true to the
% estimated attitude, in the body frame first: q_est = q_true * dq, dq = [1; dtheta/2], so
% dtheta = 2 Xi(q)' (q_est - q_true), and its covariance is 4 Xi' P_q Xi.
q = X(7:10).' / norm(X(7:10));
qt = quat_from_rotm(R);
dq = quat_mul([qt(1); -qt(2:4)], q);
dtheta = R * (2 * sign(dq(1)) * dq(2:4));
Xi = [-q(2) -q(3) -q(4); q(1) -q(4) q(3); q(4) q(1) -q(2); -q(3) q(2) q(1)];
Ptheta = (180 / pi)^2 * R * (4 * (Xi.' * P(7:10, 7:10) * Xi)) * R.';
e = {X(1:2).' - p(1:2).', X(3) - p(3), X(4:6).' - v.', rad2deg(dtheta(1:2)), rad2deg(dtheta(3))};
C = {P(1:2, 1:2), P(3, 3), P(4:6, 4:6), Ptheta(1:2, 1:2), Ptheta(3, 3)};
end

function q = quat_from_rotm(R)
% Unit quaternion [w; x; y; z] of a rotation matrix, the Hamilton convention R = R(q)
t = trace(R);
if t > 0
    s = 2 * sqrt(1 + t);
    q = [s / 4; (R(3, 2) - R(2, 3)) / s; (R(1, 3) - R(3, 1)) / s; (R(2, 1) - R(1, 2)) / s];
else
    [~, i] = max(diag(R));
    j = mod(i, 3) + 1;
    k = mod(i + 1, 3) + 1;
    s = 2 * sqrt(1 + R(i, i) - R(j, j) - R(k, k));
    q = zeros(4, 1);
    q(1) = (R(k, j) - R(j, k)) / s;
    q(i + 1) = s / 4;
    q(j + 1) = (R(j, i) + R(i, j)) / s;
    q(k + 1) = (R(k, i) + R(i, k)) / s;
end
q = q / norm(q);
end

function r = quat_mul(a, b)
r = [a(1) * b(1) - a(2:4).' * b(2:4); a(1) * b(2:4) + b(1) * a(2:4) + cross(a(2:4), b(2:4))];
end
