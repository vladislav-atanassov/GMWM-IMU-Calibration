function tests = test_mekf
% Checks of the multiplicative EKF in +mekf against references that do not share its code:
% MATLAB's quaternion class, exact nonlinear propagation, finite differences, and Monte Carlo
% runs on data simulated from the filter's own model. On such data a correct filter's errors
% follow its covariance: their normalized squares average to the state dimension, and its
% 95% intervals cover 95% of them. A filter with the wrong noise model must fail the same check.
% Run from the repository root: runtests("matlab/mekf/tests")
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
here = fileparts(mfilename("fullpath"));
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(here, "..")));
end

function testRotationsMatchToolbox(testCase)
rng(1);
for v = [zeros(3, 1) 2*randn(3, 50)]
    p = unit(randn(4, 1));
    [q, reset] = mekf.rotate(p, v);
    dq = quaternion(v.', "rotvec");
    verifyEqual(testCase, q, compact(quaternion(p.') * dq).', AbsTol=1e-14);
    verifyEqual(testCase, reset, rotmat(dq, "frame"), AbsTol=1e-14);
    % q and -q represent the same attitude. Compare the shortest rotation.
    coeff = compact(dq);
    shortest = quaternion(coeff * sign(coeff(1)));
    verifyEqual(testCase, mekf.relative_rotation(p, q), rotvec(shortest).', AbsTol=1e-12);
end
end

function testRightJacobianMatchesFiniteDifferences(testCase)
rng(2);
for v = [2 * randn(3, 20), 1e-7 * randn(3, 5)]
    d = 1e-7 * randn(3, 1);
    [q, ~, J] = mekf.rotate([1;0;0;0], v);
    exact = mekf.relative_rotation(q, compact(quaternion((v+d).', "rotvec")).');
    verifyLessThan(testCase, norm(J * d - exact) / norm(d), 1e-6);
end
end

function testErrorTransitionIsExactToFirstOrder(testCase)
% Perturb the estimate, propagate both it and the perturbed truth through the nonlinear model
% with the same gyro reading, and compare the error that comes out with Phi times the error in.
rng(3);
model = mekf.gyro_model(board_profile(), 104);
for still = [false true]
    for k = 1:20
        s = mekf.init(unit(randn(4, 1)), model, 0.01, 0.01);
        s.b = 0.01 * randn(3, 1);
        s.g = 0.01 * randn(numel(s.g), 1);
        gyro = 3 * randn(3, 1);
        dx = 1e-6 * randn(size(s.P, 1), 1);
        [qt, bt, gt] = truth_from(s, dx);
        [s1, Phi] = mekf.predict(s, gyro, still);
        rate = ~still * (gyro - bt - model.E * gt);
        qt = compact(quaternion(qt.') * quaternion(rate.' * s.dt, "rotvec")).';
        dx1 = [mekf.relative_rotation(s1.q, qt); bt - s1.b; model.gm_phi .* gt - s1.g];
        verifyLessThan(testCase, norm(dx1 - Phi * dx) / norm(dx1), 1e-4);
    end
end
end

function testAccelJacobianMatchesFiniteDifferences(testCase)
rng(4);
model = mekf.gyro_model(board_profile(), 104);
for k = 1:20
    s = mekf.init(unit(randn(4, 1)), model, 0.01, 0.01);
    [~, ~, H] = mekf.update_accel(s, [0 0 1], 1e-3);
    h = @(d) row3(rotmat(quaternion(s.q.') * quaternion(d.', "rotvec"), "point"));
    J = zeros(3);
    for i = 1:3
        e = zeros(3, 1);
        e(i) = 1e-6;
        J(:, i) = (h(e) - h(-e)) / 2e-6;
    end
    verifyEqual(testCase, H(:, 1:3), J, AbsTol=1e-9);
end
end

function testPredictionCovarianceMatchesMonteCarlo(testCase)
% Many truths start from the estimate plus a draw from P and run through the model's noise
% while the filter predicts with one shared gyro reading. After 2 s of rotation their
% normalized errors must average to the state dimension n, within 3 standard errors.
rng(5);
fs = 104;
model = mekf.gyro_model(loud_profile(), fs);
M = 4000;
s = mekf.init(unit(randn(4, 1)), model, deg2rad(2), deg2rad(0.5));
s.b = deg2rad([0.2; -0.1; 0.3]);
n = size(s.P, 1);
x0 = chol(s.P, "lower") * randn(n, M);
Q = quaternion(s.q.') .* quaternion(x0(1:3, :).', "rotvec");
B = s.b + x0(4:6, :);
G = s.g + x0(7:end, :);
for k = 1:2*fs
    t = (k - 1) / fs;
    gyro = [1.5 * sin(2*pi*0.7*t); 2 * cos(2*pi*0.4*t); 1.0];
    W = gyro - B - model.E * G - sqrt(model.R) .* randn(3, M);
    Q = Q .* quaternion(W.' / fs, "rotvec");
    B = B + sqrt(model.q_rw) .* randn(3, M);
    G = model.gm_phi .* G + sqrt(model.gm_var .* (1 - model.gm_phi.^2)) .* randn(numel(s.g), M);
    s = mekf.predict(s, gyro, false);
end
err = [rotvec(conj(quaternion(s.q.')) .* Q).'; B - s.b; G - s.g];
nees = sum(err .* (s.P \ err), 1);
verifyLessThan(testCase, abs(mean(nees) - n), 3 * sqrt(2 * n / M));
end

function testFilterIsConsistentInMotion(testCase)
% 60 runs of 30 s rotating about all three axes, with the board's noise model and the
% datasheet's accelerometer noise, started as a real filter starts: tilt from the
% accelerometer (0.05 deg), heading unknown (2 deg), bias 0.5 dps. Every second, the mean
% normalized error over the runs must lie inside its two-sided 99% chi-square interval at
% least 90% of the time.
rng(6);
fs = 104;
N = 30 * fs;
M = 60;
model = mekf.gyro_model(board_profile(), fs);
accelSd = accel_sd(fs);
checks = fs:fs:N;
nees = zeros(numel(checks), M);
t = (0:N-1).' / fs;
for r = 1:M
    rate = rotation_rates(t);
    s = mekf.init(unit(randn(4, 1)), model, deg2rad([0.05 2]), deg2rad(0.5));
    sim = simulate(s, model, accelSd, rate);
    c = 1;
    for k = 1:N
        s = mekf.update_accel(s, sim.accel(k, :), accelSd);
        if k == checks(c)
            e = [mekf.relative_rotation(s.q, sim.q(k, :).'); ...
                 sim.b(k, :).' - s.b; sim.g(k, :).' - s.g];
            nees(c, r) = e.' * (s.P \ e);
            c = min(c + 1, numel(checks));
        end
        s = mekf.predict(s, sim.gyro(k, :), false);
    end
end
n = size(s.P, 1);
bounds = 2 * gammaincinv([0.005 0.995], n * M / 2) / M;
inside = mean(mean(nees, 2) > bounds(1) & mean(nees, 2) < bounds(2));
verifyGreaterThanOrEqual(testCase, inside, 0.9);
end

function testHeadingStaysUnobservableAfterLargeCorrections(testCase)
% A 2-degree error in every direction makes the first accelerometer updates correct the tilt by
% degrees. Gravity never shows heading, so heading's normalized error must stay at its one
% degree of freedom, within its 99% interval, after 30 s of rotation. With the first-order
% covariance reset it rose to about 3 (see correct.m).
rng(8);
fs = 104;
N = 30 * fs;
M = 60;
model = mekf.gyro_model(board_profile(), fs);
accelSd = accel_sd(fs);
t = (0:N-1).' / fs;
nees = zeros(M, 1);
for r = 1:M
    rate = rotation_rates(t);
    s = mekf.init(unit(randn(4, 1)), model, deg2rad(2), deg2rad(0.5));
    sim = simulate(s, model, accelSd, rate);
    for k = 1:N
        s = mekf.update_accel(s, sim.accel(k, :), accelSd);
        if k < N
            s = mekf.predict(s, sim.gyro(k, :), false);
        end
    end
    v = row3(mekf.quat_rotm(s.q));
    e = mekf.relative_rotation(s.q, sim.q(N, :).');
    nees(r) = (v.' * e)^2 / (v.' * s.P(1:3, 1:3) * v);
end
bounds = 2 * gammaincinv([0.005 0.995], M / 2) / M;
verifyGreaterThan(testCase, mean(nees), bounds(1));
verifyLessThan(testCase, mean(nees), bounds(2));
end

function testWindowIntervalsCoverWhenTheModelIsRight(testCase)
% The E08 schedule on a simulated still board lying nearly level: zero-rate references, then
% windows with none. With the board's model the filter's 95% intervals for the accrued rotation
% must cover about 95% of the windows. With the datasheet model (white noise, constant bias) on
% the same data they must fail on z, here the axis gravity does not observe.
rng(7);
fs = 104;
model = mekf.gyro_model(board_profile(), fs);
datasheet = mekf.gyro_model(datasheet_profile(), fs);
accelSd = accel_sd(fs);
[still, starts, ends, N] = schedule(fs, 20, 5, 30, 6);
M = 25;
z = struct("model", [], "datasheet", []);
for r = 1:M
    level = compact(quaternion([deg2rad(2) * randn(1, 2), 2 * pi * rand], "rotvec")).';
    s = mekf.init(level, model, deg2rad([0.05 1]), deg2rad(0.5));
    sim = simulate(s, model, accelSd, zeros(N, 3));
    for name = ["model" "datasheet"]
        f = s;
        if name == "datasheet"
            f = mekf.init(s.q, datasheet, deg2rad([0.05 1]), deg2rad(0.5));
        end
        out = mekf.replay(f, sim.gyro, sim.accel, accelSd, still, starts, ends);
        sd = sqrt([squeeze(out.cov(1, 1, :)), squeeze(out.cov(2, 2, :)), squeeze(out.cov(3, 3, :))]);
        z.(name) = [z.(name); out.rot ./ sd]; % the true accrued rotation is zero
    end
end
covered = mean(abs(z.model) < 1.96, "all");
fprintf("95%% intervals cover %.3f with the model, z axis %.3f with the datasheet\n", ...
    covered, mean(abs(z.datasheet(:, 3)) < 1.96));
verifyGreaterThan(testCase, covered, 0.92);
verifyLessThan(testCase, covered, 0.98);
verifyLessThan(testCase, mean(abs(z.datasheet(:, 3)) < 1.96), 0.8);
end

function rate = rotation_rates(t)
rate = [0.6 0.5 0.8] .* sin(2*pi * (t * [0.13 0.21 0.07] + rand(1, 3)));
end

function sim = simulate(s, model, accelSd, rate)
% Truth for the filter s: it starts at s's estimate plus a draw from s.P, rotates at rate
% (N x 3, rad/s, held over each sample), and the sensors read it through model's noise.
fs = model.fs;
N = size(rate, 1);
x0 = chol(s.P, "lower") * randn(size(s.P, 1), 1);
[q0, b0, g0] = truth_from(s, x0);
b = b0.' + [zeros(1, 3); cumsum(sqrt(model.q_rw.') .* randn(N - 1, 3))];
g = zeros(N, numel(g0));
for j = 1:numel(g0)
    e = sqrt(model.gm_var(j) * (1 - model.gm_phi(j)^2)) * randn(N - 1, 1);
    g(:, j) = filter(1, [1 -model.gm_phi(j)], [g0(j); e]);
end
q = repmat(quaternion(q0.'), N, 1);
if any(rate, "all")
    dq = quaternion(rate / fs, "rotvec");
    for k = 1:N-1
        q(k+1) = q(k) * dq(k);
    end
end
accel = rotateframe(q, [0 0 1]) + accelSd * randn(3, N).';
gyro = rate + b + g * model.E.' + sqrt(model.R.') .* randn(N, 3);
sim = struct("q", compact(q), "b", b, "g", g, "gyro", gyro, "accel", accel);
end

function [q, b, g] = truth_from(s, dx)
q = compact(quaternion(s.q.') * quaternion(dx(1:3).', "rotvec")).';
b = s.b + dx(4:6);
g = s.g + dx(7:end);
end

function [still, starts, ends, N] = schedule(fs, startup, update, score, n)
% startup seconds of reference, then n times: update seconds of reference, score without
period = (update + score) * fs;
N = startup * fs + n * period + update * fs;
starts = startup * fs + update * fs + (0:n-1).' * period + 1;
ends = starts + score * fs;
still = true(N, 1);
for w = 1:n
    still(starts(w):ends(w) - 1) = false;
end
end

function p = board_profile()
% Rounded from E01's x and E04's y and z fits, the profile E06 uses
p = struct("density", {3.5, 0, 0}, "tc", {[1.55 25.8], [0.0054 9.65], [0.0058 9.69]}, ...
           "std", {[2.83 3.47], [20.1 2.27], [21.7 2.59]}, "K", {0.0596, 0.0877, 0.105});
end

function p = datasheet_profile()
p = struct("density", {5, 5, 5}, "tc", {[], [], []}, "std", {[], [], []}, "K", {0, 0, 0});
end

function p = loud_profile()
% A hundred times the board's noise, so the process noise dominates the starting covariance
p = board_profile();
for a = 1:3
    p(a).density = 100 * max(p(a).density, 3);
    p(a).std = 100 * p(a).std;
    p(a).K = 100 * p(a).K;
end
end

function sd = accel_sd(fs)
sd = 90e-6 * sqrt(fs / 2); % datasheet 90 ug/sqrt(Hz), in g per sample
end

function q = unit(q)
q = q / norm(q);
end

function v = row3(R)
v = R(3, :).';
end
