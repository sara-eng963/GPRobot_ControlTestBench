function [raw, info] = import_experiment_data(filename)
% Import raw CANopen speed experiment CSV without applying drive scaling.
% One row per acquisition cycle. Missing values are NaN, not zero.
% Receive timestamps describe fresh measurements, not cached values.

required = {'sample_id','time_us','operating_mode', ...
    'target_velocity_raw','actual_position_raw','actual_velocity_raw', ...
    'tx_time_us','position_rx_time_us','velocity_rx_time_us','feedback_valid'};
optional = {'target_position_raw','actual_current_raw','current_rx_time_us', ...
    'system_voltage_raw','voltage_rx_time_us','pwm_output_raw','pwm_rx_time_us', ...
    'temperature_raw','statusword','controlword','alarm_code','sync_time_us'};

opts = detectImportOptions(filename,'VariableNamingRule','preserve');
assert(all(ismember(required,opts.VariableNames)), ...
    'PE:MissingColumns','Required CSV columns are missing: %s', ...
    strjoin(setdiff(required,opts.VariableNames),' , '));
fields = intersect([required optional],opts.VariableNames,'stable');
opts = setvartype(opts,fields,'double');
opts.ImportErrorRule = 'error';
opts.MissingRule = 'fill';
raw = readtable(filename,opts);
assert(height(raw)>=2,'PE:TooFewSamples','At least two rows are required.');

% CANopen raw fields and microsecond timestamps are integer-valued.
for k = 1:numel(fields)
    x = raw.(fields{k});
    x = x(~isnan(x));
    assert(all(isfinite(x) & abs(x)<=flintmax & x==fix(x)), ...
        'PE:InvalidRawValue','Invalid raw values in %s.',fields{k});
end
for field = {'sample_id','time_us','operating_mode','feedback_valid'}
    x = raw.(field{1});
    assert(all(isfinite(x)), 'PE:MissingValue','Missing %s.',field{1});
end
assert(all(raw.sample_id>=0) && all(diff(raw.sample_id)>0), ...
    'PE:SampleOrder','Sample IDs must be nonnegative and strictly increasing.');
assert(all(raw.time_us>=0) && all(diff(raw.time_us)>0), ...
    'PE:TimeOrder','Cycle timestamps must be nonnegative and strictly increasing.');
assert(all(ismember(raw.feedback_valid,[0 1])), ...
    'PE:InvalidFlag','feedback_valid must be 0 or 1.');
assert(all(raw.operating_mode==3), ...
    'PE:UnsupportedMode','This initial importer accepts speed mode (3) only.');
assert(all(isfinite(raw.target_velocity_raw)), ...
    'PE:MissingCommand','A scheduled target velocity is required in each row.');

% Every fresh observation must have its own receive timestamp.
pairs = {'actual_position_raw','position_rx_time_us'; ...
         'actual_velocity_raw','velocity_rx_time_us'; ...
         'actual_current_raw','current_rx_time_us'; ...
         'system_voltage_raw','voltage_rx_time_us'; ...
         'pwm_output_raw','pwm_rx_time_us'};
for k = 1:size(pairs,1)
    valueName = pairs{k,1}; timeName = pairs{k,2};
    present = ismember(pairs(k,:),raw.Properties.VariableNames);
    assert(all(present) || ~any(present), ...
        'PE:MissingPair','%s and %s must appear together.',valueName,timeName);
    if ~all(present), continue; end
    value = raw.(valueName); stamp = raw.(timeName);
    assert(isequal(isnan(value),isnan(stamp)), ...
        'PE:MissingTimestamp','Value/timestamp mismatch for %s.',valueName);
    stamp = stamp(~isnan(stamp));
    assert(all(stamp>=0) && all(diff(stamp)>0), ...
        'PE:ReceiveOrder','Receive timestamps must increase for %s.',valueName);
end
for field = {'tx_time_us','sync_time_us'}
    if ~ismember(field{1},raw.Properties.VariableNames), continue; end
    stamp = raw.(field{1}); stamp = stamp(~isnan(stamp));
    assert(all(stamp>=0) && all(diff(stamp)>0), ...
        'PE:TransmitOrder','Invalid transmission timestamps in %s.',field{1});
end
assert(all(~logical(raw.feedback_valid) | ...
    (~isnan(raw.actual_position_raw) & ~isnan(raw.actual_velocity_raw))), ...
    'PE:InvalidFeedback','Valid feedback row is missing position or velocity.');

% Report acquisition quality; do not interpolate or discard any raw rows.
dt = diff(raw.time_us);
info.samples = height(raw);
info.duration_s = (raw.time_us(end)-raw.time_us(1))*1e-6;
info.median_cycle_period_us = median(dt);
info.missing_cycles = sum(diff(raw.sample_id)-1);
info.valid_feedback_rows = nnz(raw.feedback_valid);
info.position_samples = nnz(~isnan(raw.actual_position_raw));
info.velocity_samples = nnz(~isnan(raw.actual_velocity_raw));
info.current_samples = 0;
if ismember('actual_current_raw',raw.Properties.VariableNames)
    info.current_samples = nnz(~isnan(raw.actual_current_raw));
end
end
