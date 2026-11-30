function r = quat_mul(p, q)
% Hamilton product p * q of quaternions [w; x; y; z]
pw = p(1); pv = p(2:4); qw = q(1); qv = q(2:4);
r = [pw * qw - pv.' * qv; pw * qv + qw * pv + cross(pv, qv)];
end
