function q = level(accel)
% Attitude [w; x; y; z] (body to navigation, navigation z up) whose up axis matches the
% accelerometer reading at rest, with zero heading: the smallest rotation taking the
% measured up direction in the body onto navigation z.
u = accel(:) / norm(accel);
axis = cross(u, [0; 0; 1]);
s = norm(axis);
c = u(3);
if s < 1e-12
    q = [1; 0; 0; 0] * (c > 0) + [0; 1; 0; 0] * (c <= 0);
else
    q = mekf.rotate([1; 0; 0; 0], atan2(s, c) * axis / s);
end
end
