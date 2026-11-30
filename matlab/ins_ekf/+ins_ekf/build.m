function exe = build(variant, exe, modelDir, defines)
% Build the PC replay of external/stm32_ekf's EKF: "original", "fixed" or "gyro" (see
% firmware/ins_ekf/host/build.py). The gyro variant compiles in the gyro_model.h in modelDir
% ("" for the others); defines are compile-time settings such as "EKF_YAW_SD_DEG=2".

% Using the bachelor's thesis of my orange headed friend for ekf algo demonstration:
% https://gitlab.com/tu-sofia010/stm32_ekf

root = fileparts(fileparts(fileparts(fileparts(mfilename("fullpath")))));
script = fullfile(root, "firmware", "ins_ekf", "host", "build.py");
cmd = sprintf('python "%s" %s "%s"', script, variant, exe);
if nargin > 2 && strlength(modelDir) > 0
    cmd = sprintf('%s --model-dir "%s"', cmd, modelDir);
end
if nargin > 3
    cmd = cmd + join(" -D " + string(defines), "");
end
[status, out] = system(cmd);
assert(status == 0, "Building the %s variant failed:\n%s", variant, out);
end
