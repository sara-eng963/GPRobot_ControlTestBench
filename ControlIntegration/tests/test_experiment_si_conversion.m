% Test conversion with explicitly synthetic scaling and independent timestamps.
peDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(peDir,'ParameterEstimation'));

rawFixture = table([0;1;3;4],1e6+[0;2000;6000;8000],3*ones(4,1), ...
    [0;60;-60;0],[1000;33768;NaN;-31768],[0;600;NaN;-600], ...
    [0;NaN;NaN;2000],1e6+[50;2050;6050;8050], ...
    1e6+[100;2100;NaN;8100],1e6+[150;2150;NaN;8150], ...
    1e6+[200;NaN;NaN;8200],[1;1;0;1], ...
    'VariableNames',{'sample_id','time_us','operating_mode', ...
    'target_velocity_raw','actual_position_raw','actual_velocity_raw', ...
    'actual_current_raw','tx_time_us','position_rx_time_us', ...
    'velocity_rx_time_us','current_rx_time_us','feedback_valid'});
csvPath = [tempname '.csv'];
cleanupCSV = onCleanup(@() delete(csvPath));
writetable(rawFixture,csvPath);
[raw,~] = import_experiment_data(csvPath);

% Synthetic 9:1 gearbox, 32768 counts per motor revolution.
% Command: RPM. Feedback: 0.1 RPM/count. Current: 0.5 mA/count.
% These values verify arithmetic, not hardware scaling.
scale = struct('position_rad_per_count',2*pi/(32768*9), ...
    'position_zero_raw',1000,'velocity_rad_s_per_raw',2*pi/(60*10*9), ...
    'target_velocity_rad_s_per_raw',2*pi/(60*9), ...
    'current_A_per_raw',1/2000,'status','synthetic');

data = convert_experiment_to_si(raw,scale);
s = data.si;
tol = 1e-12;
fprintf('\n=== EXPERIMENT SI CONVERSION ===\n');
assert(isequaln(raw,data.raw) && strcmp(data.scale.status,'synthetic'));
fprintf('Raw data and scaling provenance retained: PASS\n');
assert(max(abs(s.q_rad([1 2 4])-[0;2*pi/9;-2*pi/9]))<tol);
fprintf('Position scale and zero offset: PASS\n');
assert(max(abs(s.qd_rad_s([1 2 4])-[0;2*pi/9;-2*pi/9]))<tol);
assert(max(abs(s.qd_ref_rad_s-[0;2*pi/9;-2*pi/9;0]))<tol);
fprintf('Independent command and feedback velocity scales: PASS\n');
assert(data.time_origin_us==1e6 && max(abs(s.time_s-[0;0.002;0.006;0.008]))<tol);
assert(abs(s.tx_time_s(2)-0.00205)<tol && ...
    abs(s.position_rx_time_s(2)-0.0021)<tol && ...
    abs(s.velocity_rx_time_s(2)-0.00215)<tol && ...
    abs(s.current_rx_time_s(4)-0.0082)<tol);
fprintf('Independent timestamps and common origin: PASS\n');
assert(isnan(s.q_rad(3)) && isnan(s.qd_rad_s(3)) && ...
    ~s.feedback_valid(3) && s.current_reported_A(1)==0 && ...
    isnan(s.current_reported_A(2)) && abs(s.current_reported_A(4)-1)<tol);
fprintf('Missing values, flags and valid zero preserved: PASS\n');
noCurrent = removevars(raw,{'actual_current_raw','current_rx_time_us'});
d = convert_experiment_to_si(noCurrent,scale);
assert(all(isnan(d.si.current_reported_A)) && all(isnan(d.si.current_rx_time_s)));
d = convert_experiment_to_si(raw,rmfield(scale,'current_A_per_raw'));
assert(all(isnan(d.si.current_reported_A)) && isequaln(d.raw,raw));
fprintf('Missing current channel or scaling: PASS\n');
bad = scale; bad.velocity_rad_s_per_raw = 0;
expect_scale_error(raw,bad,'PE:InvalidScale');
expect_scale_error(raw,rmfield(scale,'target_velocity_rad_s_per_raw'),'PE:MissingScale');
fprintf('Invalid or missing scaling rejection: PASS\n');
clear cleanupCSV
fprintf('FINAL RESULT: PASS\n');

function expect_scale_error(raw,scale,expectedID)
try
    convert_experiment_to_si(raw,scale);
catch ME
    assert(strcmp(ME.identifier,expectedID),'Expected %s, got %s',expectedID,ME.identifier);
    return;
end
error('PE:UnexpectedSuccess','Expected rejection: %s',expectedID);
end
