function J = so3_jr(v)
% Right Jacobian of SO(3) at the rotation vector v: Exp(v + d) = Exp(v) Exp(J d) to first order
% in d. A rate error held over one sample turns into attitude error through it.
a = norm(v);
S = mekf.skew(v);
if a < 1e-5
    J = eye(3) - S / 2 + S * S / 6;
else
    J = eye(3) - (1 - cos(a)) / a^2 * S + (a - sin(a)) / a^3 * (S * S);
end
end
