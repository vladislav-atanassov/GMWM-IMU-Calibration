function v = quat_log(q)
% Rotation vector [rad] of the unit quaternion q = [w; x; y; z], with angle in [0, pi]
if q(1) < 0
    q = -q;
end
s = norm(q(2:4));
if s < 1e-8
    v = 2 * q(2:4) / q(1);
else
    v = 2 * atan2(s, q(1)) * q(2:4) / s;
end
end
