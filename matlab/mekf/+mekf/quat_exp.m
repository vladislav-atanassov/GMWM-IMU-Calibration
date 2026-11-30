function q = quat_exp(v)
% Unit quaternion [w; x; y; z] of the rotation vector v [rad]: angle |v| about v
a = norm(v);
if a < 1e-8
    q = [1; v(:) / 2]; % second-order terms are below double precision here
    q = q / norm(q);
else
    q = [cos(a / 2); sin(a / 2) * v(:) / a];
end
end
