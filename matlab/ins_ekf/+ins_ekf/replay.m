function out = replay(exe, messages, every)
% Run messages (rows kind, t_us, v1..v9, see firmware/ins_ekf/host/ins_replay.c) through a
% replay built by ins_ekf.build. Returns, after every correction and every [every]th prediction,
% t_us and kind (1 prediction, 3 correction), the state X (rows) and its covariance P (n x n x rows).
work = tempname;
mkdir(work);
cleanup = onCleanup(@() rmdir(work, "s"));
in = fullfile(work, "messages.csv");
states = fullfile(work, "states.csv");
writematrix(messages, in);
[status, log] = system(sprintf('"%s" "%s" "%s" %d', exe, in, states, every));
assert(status == 0, "The replay failed:\n%s", log);
S = readmatrix(states);
n = round((-1 + sqrt(1 + 4 * (size(S, 2) - 2))) / 2);
assert(size(S, 2) == 2 + n + n^2, "Unexpected state file width %d", size(S, 2));
out.t_us = S(:, 1);
out.kind = S(:, 2);
out.X = S(:, 3:2+n);
out.P = permute(reshape(S(:, 3+n:end).', n, n, []), [2 1 3]);
end
