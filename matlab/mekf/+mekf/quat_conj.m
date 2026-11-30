function q = quat_conj(q)
% Conjugate of q = [w; x; y; z], the inverse rotation of a unit quaternion
q = [q(1); -q(2:4)];
end
