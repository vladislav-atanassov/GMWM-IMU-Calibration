function d = exp_data()
% MATLAB and R consume the same window prepared by run.py.
addpath(exp_path("matlab"));
d = read_imu_log(getenv("EXP_DATA"));
end
