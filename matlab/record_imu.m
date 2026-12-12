function data = record_imu(port, seconds)
% Both boards use the same Python recorder. Keep the raw file only for decoding.
work = tempname;
mkdir(work);
cleanup = onCleanup(@() rmdir(work, "s"));
file = fullfile(work, "recording.bin");
assert(isfinite(seconds) && seconds > 0, "Enter a positive recording duration");
cmd = sprintf('python -m gmwm record "%s" -p "%s" --sample-time %fs', file, port, seconds);
assert(system(cmd) == 0, "Recording failed");
data = read_imu_log(file);
assert(data.samples >= floor(seconds * data.fs), "Recording ended early");
end
