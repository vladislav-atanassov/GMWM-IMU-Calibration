function A = gyro_basis(tau, tc, fs)
% Columns multiply density^2, each stationary std^2 and K^2 respectively.
tau = tau(:);
m = tau / 2;
l = 1 ./ (fs * tc(:).');
phi = exp(-l);
num = -m * expm1(-2*l) - 3*phi + 4*phi.^(m+1) - phi.^(2*m+1);

% At short scales the constant through quadratic terms cancel. Evaluate
% the remaining series in parallel. For m >= 1, (2*m+1)*l is at most 0.3
% here, so truncating after degree 16 gives error below double precision.
small = m * l <= 0.1;
if any(small, "all")
    [i,j] = find(small);
    x = m(i);
    r = reshape(l(j), [], 1);
    k = 3:16;
    terms = 4*((x+1).*r).^k - ((2*x+1).*r).^k - x.*(2*r).^k - 3*r.^k;
    num(small) = terms * ((-1).^k ./ factorial(k)).';
end
gm = 2 * num ./ (tau * expm1(-l)).^2;
A = 1e-6 * [fs ./ (2*tau), gm, (tau.^2 + 2) ./ (12*fs*tau)];
end
