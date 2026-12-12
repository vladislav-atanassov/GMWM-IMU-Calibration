function [q, reset, J] = rotate(q, phi)
% Apply a body-frame rotation vector to [w; x; y; z]. The same increment
% rotates attitude errors into the new body frame in both filter steps.
a = norm(phi);
if a == 0
    reset = eye(3);
    J = eye(3);
    return
end
half = a / 2;
c = cos(half);
v = (sin(half) / a) * phi;
u = q(2:4);
q = [q(1)*c - u.'*v; q(1)*v + c*u + cross(u, v)];
q = q / norm(q);
if nargout > 1
    reset = mekf.quat_rotm([c; v]).';
end
if nargout > 2
    % Right Jacobian of SO(3) for a rate error held over the sample.
    S = mekf.skew(phi);
    if a < 1e-5
        J = eye(3) - S / 2 + S * S / 6;
    else
        J = eye(3) - (1 - cos(a)) / a^2 * S + (a - sin(a)) / a^3 * (S * S);
    end
end
end
