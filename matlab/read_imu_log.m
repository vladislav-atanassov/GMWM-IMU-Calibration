function d = read_imu_log(file, window)
% Read a gmwm recording or a decoded .json dataset. Window [from to] is in
% seconds from the first recorded sample. Only whole blocks are included.
% Gaps count towards time but the returned samples run across them.
if ~isa(file, "uint8") && endsWith(file, ".json")
    assert(nargin == 1, "Choose the window when decoding the raw recording");
    header = file;
else
    if nargin < 2
        window = [0 inf];
    end
    work = tempname;
    mkdir(work);
    cleanup = onCleanup(@() rmdir(work, "s"));
    if isa(file, "uint8")
        bytes = file;
        file = fullfile(work, "recording.bin");
        fid = fopen(file, "w");
        fwrite(fid, bytes, "uint8");
        fclose(fid);
    end
    header = fullfile(work, "data.json");
    cmd = sprintf('python -m gmwm decode "%s" "%s" --window %.17g %.17g', file, header, window(1), window(2));
    [status, message] = system(cmd);
    assert(status == 0, "Cannot decode %s with gmwm. %s", file, message);
    if ~isempty(message)
        warning("%s", message);
    end
end
d = load_dataset(header);
end

function d = load_dataset(header)
h = jsondecode(fileread(header));
fid = fopen(fullfile(fileparts(header), h.samples_file), "r", "ieee-le");
assert(fid >= 0, "Cannot open %s", h.samples_file);
closer = onCleanup(@() fclose(fid));
d.dataset = string(h.dataset);
d.window_s = string(h.window_s);
d.fs = h.fs;
d.samples = h.samples;
d.t0 = h.t0_s;
d.seq = h.seq(:);
d.lost = h.lost_blocks;
if d.lost
    warning("%d blocks lost in %d gaps", d.lost, nnz(diff(d.seq) > 1));
end
if isfield(h, "gyro_scale")
    raw = reshape(fread(fid, inf, "*int16"), 6, []).';
    d.gyro_scale = h.gyro_scale;
    d.accel_scale = h.accel_scale;
    d.gyro = double(raw(:, 1:3)) * h.gyro_scale;   % dps
    d.accel = double(raw(:, 4:6)) * h.accel_scale; % g
    d.temp = h.temp(:);                           % degC per block
    d.temp_k = (1:numel(d.seq)).' * h.frames_per_block;
else
    raw = reshape(fread(fid, inf, "uint16"), 2, []).';
    d.clean = raw(:, 1);
    d.noisy = raw(:, 2);
end
assert(size(raw, 1) == h.samples, "Samples do not match %s", header);
end
