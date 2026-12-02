% Synthetic raw CSV test; no actuator or Simulink simulation required.
peDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(peDir,'ParameterEstimation'));

rawFixture = table([0;1;3;4],[0;2000;6000;8000],3*ones(4,1), ...
    [0;100;100;0],[0;5;NaN;14],[0;20;NaN;0],[0;NaN;NaN;2000], ...
    [50;2050;6050;8050],[100;2100;NaN;8100], ...
    [150;2150;NaN;8150],[200;NaN;NaN;8200],[1;1;0;1], ...
    'VariableNames',{'sample_id','time_us','operating_mode', ...
    'target_velocity_raw','actual_position_raw','actual_velocity_raw', ...
    'actual_current_raw','tx_time_us','position_rx_time_us', ...
    'velocity_rx_time_us','current_rx_time_us','feedback_valid'});

csvPath = [tempname '.csv'];
cleanupCSV = onCleanup(@() delete(csvPath));
writetable(rawFixture,csvPath);
[raw,info] = import_experiment_data(csvPath);

fprintf('\n=== RAW EXPERIMENT IMPORT ===\n');
assert(isequaln(raw,rawFixture),'Raw CSV round trip changed data.');
fprintf('Raw CSV round trip: PASS\n');
assert(info.samples==4 && info.missing_cycles==1 && ...
    info.valid_feedback_rows==3 && info.position_samples==3 && ...
    info.velocity_samples==3 && info.current_samples==2 && ...
    abs(info.duration_s-0.008)<1e-12 && info.median_cycle_period_us==2000);
fprintf('Acquisition statistics: PASS\n');
assert(raw.actual_current_raw(1)==0 && isnan(raw.actual_current_raw(2)));
fprintf('Valid zero versus missing current: PASS\n');

bad = rawFixture; bad.time_us(3)=bad.time_us(2);
writetable(bad,csvPath);
expect_import_error(csvPath,'PE:TimeOrder');
fprintf('Duplicate cycle timestamp rejection: PASS\n');

bad = rawFixture; bad.current_rx_time_us(4)=NaN;
writetable(bad,csvPath);
expect_import_error(csvPath,'PE:MissingTimestamp');
fprintf('Missing receive timestamp rejection: PASS\n');

bad = rawFixture; bad.current_rx_time_us(4)=bad.current_rx_time_us(1);
writetable(bad,csvPath);
expect_import_error(csvPath,'PE:ReceiveOrder');
fprintf('Repeated receive timestamp rejection: PASS\n');

bad = rawFixture; bad.feedback_valid(3)=1;
writetable(bad,csvPath);
expect_import_error(csvPath,'PE:InvalidFeedback');
fprintf('Invalid feedback flag rejection: PASS\n');

bad = removevars(rawFixture,{'actual_current_raw','current_rx_time_us'});
writetable(bad,csvPath);
[~,infoNoCurrent] = import_experiment_data(csvPath);
assert(infoNoCurrent.current_samples==0);
fprintf('Optional current columns: PASS\n');

bad = removevars(rawFixture,'actual_velocity_raw');
writetable(bad,csvPath);
expect_import_error(csvPath,'PE:MissingColumns');
fprintf('Missing required column rejection: PASS\n');

clear cleanupCSV
fprintf('FINAL RESULT: PASS\n');

function expect_import_error(filename,expectedID)
try
    import_experiment_data(filename);
catch ME
    assert(strcmp(ME.identifier,expectedID), ...
        'Expected %s, got %s: %s',expectedID,ME.identifier,ME.message);
    return;
end
error('PE:UnexpectedSuccess','Expected rejection: %s',expectedID);
end
