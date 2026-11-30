function s = init(q, model, attitude_sd, bias_sd)
% Multiplicative EKF for attitude from gyro and accelerometer, with a gyro error model from
% gyro_model. The estimate is the attitude q = [w; x; y; z] (body to navigation, navigation z
% up), the gyro bias b [rad/s] and the Gauss-Markov terms g [rad/s]. The filter's state is the
% error of that estimate,
%   x = [dtheta; db; dg],  q_true = q * Exp(dtheta),  b_true = b + db,  g_true = g + dg,
% with dtheta in the body frame, and P is its covariance. The estimate starts at q with zero
% bias and Gauss-Markov terms. attitude_sd [rad] is [tilt heading], the standard deviations
% about the navigation frame's horizontal axes and about its vertical, or one value for all
% three; bias_sd [rad/s] is the bias's. Each Gauss-Markov state starts at its stationary
% variance.
% Start the tilt from level(accel): a tilt error of degrees makes the first update overconfident in heading.
ng = numel(model.gm_axis);
s.q = q(:) / norm(q);
s.b = zeros(3, 1);
s.g = zeros(ng, 1);
sd = attitude_sd(:);
if isscalar(sd)
    sd = [sd; sd];
end
Rnb = mekf.quat_rotm(s.q);
Patt = Rnb.' * diag([sd(1); sd(1); sd(2)].^2) * Rnb;
s.P = blkdiag((Patt + Patt.') / 2, bias_sd^2 * eye(3), diag(model.gm_var));
s.model = model;
s.dt = 1 / model.fs;
s.window = [];
end
