function rate = simulate_gyro(model, fs, N, stream)
% Simulate one axis [dps] with stationary GM terms and a walk from zero.
if nargin < 4
    stream = RandStream.getGlobalStream;
end
% Inactive terms consume no draws, as in the original WIC bootstrap.
x = zeros(N, 1);
if model.density > 0
    x = model.density * sqrt(fs/2) * randn(stream, N, 1);
end
for i = 1:numel(model.tc)
    if model.std(i) == 0
        continue;
    end
    phi = exp(-1 / (fs * model.tc(i)));
    sd = model.std(i);
    start = phi * sd * randn(stream);
    x = x + filter(sd * sqrt(1 - phi^2), [1 -phi], randn(stream, N, 1), start);
end
if model.K > 0
    x = x + model.K / sqrt(fs) * cumsum(randn(stream, N, 1));
end
rate = x / 1000;
end
