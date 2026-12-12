function v = relative_rotation(q, p)
% Shortest rotation vector from q to p, expressed in q's body frame.
% The scalar and vector parts of conj(q) * p give the half angle.
w = q.' * p;
v = q(1)*p(2:4) - p(1)*q(2:4) - cross(q(2:4), p(2:4));
if w < 0
    v = -v;
end
s = norm(v);
if s > 0
    v = (2 * atan2(s, abs(w)) / s) * v;
end
end
