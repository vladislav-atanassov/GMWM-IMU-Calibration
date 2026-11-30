function R = quat_rotm(q)
% Rotation matrix of the unit quaternion q = [w; x; y; z]: R * v rotates v by q. For the
% filter's attitude, R maps body vectors to navigation vectors.
w = q(1); v = q(2:4);
R = (w^2 - v.' * v) * eye(3) + 2 * (v * v.') + 2 * w * mekf.skew(v);
end
