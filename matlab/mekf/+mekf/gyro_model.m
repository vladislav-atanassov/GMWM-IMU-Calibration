function m = gyro_model(axes, fs)
% Discrete-time gyro error model at fs [Hz] from one noise profile per gyro axis x, y, z.
% Each entry of axes has the experiments' units (experiments/README.md):
%   density  white noise, one-sided density D [mdps/sqrt(Hz)]
%   tc, std  Gauss-Markov correlation times [s] and standard deviations [mdps], one per term
%   K        random walk [mdps/sqrt(s)]
% These are the per-sample processes GMWM fits (gmwm_physical): white noise of variance
% D^2 fs/2, AR(1) terms x(k+1) = phi x(k) + e with phi = exp(-1/(fs tc)), and a random walk
% with increments of variance K^2/fs. The filter carries them as they are, so it needs no
% discretization. Returned in rad/s:
%   R        3x1 white noise variance per sample
%   q_rw     3x1 random walk increment variance per sample
%   gm_axis  Gauss-Markov states, one row each: the axis it adds to,
%   gm_phi   its AR(1) coefficient
%   gm_var   and its stationary variance
%   E        3 x (number of Gauss-Markov states), the sum of the states on each axis
mdps = pi / 180 / 1000;
m.fs = fs;
m.R = zeros(3, 1);
m.q_rw = zeros(3, 1);
m.gm_axis = zeros(0, 1);
m.gm_phi = zeros(0, 1);
m.gm_var = zeros(0, 1);
for a = 1:3
    m.R(a) = (axes(a).density * mdps)^2 * fs / 2;
    m.q_rw(a) = (axes(a).K * mdps)^2 / fs;
    for j = 1:numel(axes(a).tc)
        m.gm_axis(end+1, 1) = a;
        m.gm_phi(end+1, 1) = exp(-1 / (fs * axes(a).tc(j)));
        m.gm_var(end+1, 1) = (axes(a).std(j) * mdps)^2;
    end
end
n = numel(m.gm_axis);
m.E = zeros(3, n);
m.E(sub2ind([3 n], m.gm_axis.', 1:n)) = 1;
end
