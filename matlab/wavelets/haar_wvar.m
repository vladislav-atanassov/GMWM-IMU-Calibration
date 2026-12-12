function [nu2, tau, v] = haar_wvar(x, J)
% Overlapping Haar wavelet variance at scales tau = 2^1 to 2^J samples.
% Pass a vector or one signal per column. By default the coarsest scale
% fits at least four times in the record. Request v for GMWM weights.
if isvector(x)
    x = x(:);
end
if nargin < 2
    J = floor(log2(size(x, 1))) - 2;
end
assert(J >= 1 && 2^J <= size(x, 1), "Too few samples for the requested Haar scales");
tau = 2.^(1:J)';
nu2 = zeros(J, size(x, 2));
if nargout > 2
    v = zeros(size(nu2));
end
for a = 1:size(x, 2)
    % A second difference of the cumulative sum subtracts adjacent half-blocks.
    signal = x(:, a);
    S = [0; cumsum(signal - mean(signal))];
    for j = 1:J
        m = tau(j) / 2;
        w = (S(2*m+1:end) - 2*S(m+1:end-m) + S(1:end-2*m)) / tau(j);
        nu2(j, a) = mean(w.^2);
        if nargout > 2
            % Both signs of each lag, with lag zero counted once.
            v(j, a) = sum(xcorr(w, "biased").^2) / numel(w);
        end
    end
end
end
