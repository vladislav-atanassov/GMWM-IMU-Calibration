function tests = test_calibration
% From the repository root, run runtests("matlab/tests").
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename("fullpath")));
for dir = ["." "wavelets" "mekf" "../experiments/lib"]
    testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, dir)));
end
end

function testReadRecording(testCase)
% The CLI decodes a temporary recording with one frame per block.
payload = [0x40 0x42 typecast(int16([256 1 -2 3 -4 5 -6]), "uint8")];
header = [0xDE 0xC0 0xDE 0xC0 2 0 16 0];
bytes = [header 7 0 0 0 payload, header 8 0 0 0 payload];
imu = read_imu_log(bytes, [1/104 inf]);
verifyEqual(testCase, imu.gyro, [1 -2 3] * 4.375e-3);
verifyEqual(testCase, imu.accel, [-4 5 -6] * 0.061e-3);
verifyEqual(testCase, imu.temp, 26);
verifyEqual(testCase, imu.seq, 8);
verifyEqual(testCase, imu.t0, 1/104);
end

function testHaarMatchesDirectConvolution(testCase)
x = [(1:35).', mod((1:35).', 7)];
[nu2, tau, v] = haar_wvar(x);
verifyEqual(testCase, tau, [2; 4; 8]);
for j = 1:numel(tau)
    h = [ones(tau(j)/2, 1); -ones(tau(j)/2, 1)] / tau(j);
    for a = 1:2
        w = conv(x(:, a), h, "valid");
        c = conv(w, flip(w)) / numel(w);
        verifyEqual(testCase, nu2(j, a), mean(w.^2), AbsTol=1e-12);
        verifyEqual(testCase, v(j, a), sum(c.^2) / numel(w), AbsTol=1e-12);
    end
end
end

function testPhysicalModel(testCase)
fs = 104;
tau = 2.^(1:14).';
times = [0.02 4];
sd = [12 3];
for n = 0:2
    m = struct("density", 3.5, "tc", times(1:n), "std", sd(1:n), "K", 0.08);
    [y, parts] = gyro_wvar(m, tau, fs);
    % At width two the Haar coefficient is half a first difference.
    expected = [m.density^2*fs/4, m.std.^2.*(1-exp(-1./(fs*m.tc)))/2, m.K^2/(4*fs)];
    verifyEqual(testCase, parts(1,:), 1e-6 * expected, RelTol=1e-12);
    [fit, loss] = fit_gyro_wvar(y, tau, y.^2, fs, n, true);
    verifyEqual(testCase, gyro_wvar(fit, tau, fs), y, RelTol=1e-5);
    verifyLessThan(testCase, loss, 1e-12);
    verifyEqual(testCase, fit, m, RelTol=1e-5);
    P = gyro_parameters(fit, true);
    P.sensor = repmat("gyro", height(P), 1);
    P.axis = repmat("x", height(P), 1);
    verifyEqual(testCase, mekf.gyro_axis(P, "x"), fit);
end
end

function testBootstrapAndIntervals(testCase)
fs = 100;
tau = 2.^(1:8).';
m = struct("density", 4, "tc", [], "std", [], "K", 7);
y = gyro_wvar(m, tau, fs);
args = {y, tau, y.^2, fs, 4096, [0 0; 0 1], 16, 42, 0};
[result, radius] = select_gyro(args{:});
verifyEqual(testCase, result, select_gyro(args{:}));
verifyEqual(testCase, result.best, 2);
verifyEqual(testCase, result.wic, result.loss + result.optimism);
verifyEqual(testCase, result.deltaSE(result.best), 0);
P = gyro_parameters(result.models(result.best), true, radius);
verifyTrue(testCase, all(P.ci_low < P.value & P.value < P.ci_high));
end

function testFitFromSamples(testCase)
m = struct("density", 4, "tc", [], "std", [], "K", 0);
rate = simulate_gyro(m, 100, 16384, RandStream("mt19937ar", "Seed", 11));
fit = fit_gyro(rate, 100, 0);
verifyEqual(testCase, fit.density, m.density, RelTol=0.05);
end
