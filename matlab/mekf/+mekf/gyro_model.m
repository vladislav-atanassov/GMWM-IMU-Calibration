function m = gyro_model(axes, fs)
% Discrete-time gyro error model at fs [Hz] from one noise profile per gyro axis x, y, z.
% Each entry of axes has the experiments' units (experiments/README.md):
%   density  white noise, one-sided density D [mdps/sqrt(Hz)]
%   tc, std  row vectors of GM correlation times [s] and standard deviations [mdps]
%   K        random walk [mdps/sqrt(s)]
% The filter uses rad/s and orders errors as [attitude; bias; GM states].
mdps = pi / 180 / 1000;
m.fs = fs;
m.R = ([axes.density].' * mdps).^2 * fs / 2;
m.q_rw = ([axes.K].' * mdps).^2 / fs;
m.gm_axis = repelem((1:3).', arrayfun(@(p) numel(p.tc), axes(:)));
m.gm_phi = exp(-1 ./ (fs * reshape([axes.tc], [], 1)));
m.gm_var = (reshape([axes.std], [], 1) * mdps).^2;
m.E = double((1:3).' == m.gm_axis.');

% At rest, only the bias and GM states evolve. During motion the gyro
% errors measured by H also drive the attitude through the right Jacobian.
m.H = [zeros(3), eye(3), m.E];
m.Phi = diag([ones(6,1); m.gm_phi]);
m.Q = diag([zeros(3,1); m.q_rw; m.gm_var .* (1 - m.gm_phi.^2)]);
end
