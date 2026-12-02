function data = convert_experiment_to_si(raw, scale)
% Convert validated raw experiment data into SI without synchronizing it.
% Input raw must come from import_experiment_data. No drive-specific defaults.
% Each gain converts one raw unit to an output-side SI unit, including sign.
% Current is reported current, not necessarily signed torque-producing current.

fields = {'position_rad_per_count','position_zero_raw', ...
    'velocity_rad_s_per_raw','target_velocity_rad_s_per_raw'};
for k = 1:numel(fields)
    f = fields{k};
    assert(isfield(scale,f),'PE:MissingScale','Missing scale: %s.',f);
    validateattributes(scale.(f),{'numeric'},{'real','scalar','finite'});
end
assert(all([scale.position_rad_per_count,scale.velocity_rad_s_per_raw, ...
    scale.target_velocity_rad_s_per_raw]~=0), ...
    'PE:InvalidScale','Position and velocity scale factors must be nonzero.');
assert(isfield(scale,'status') && any(strcmp(scale.status, ...
    {'synthetic','provisional','verified'})), ...
    'PE:ScaleStatus','Declare scaling status: synthetic, provisional or verified.');
if isfield(scale,'current_A_per_raw')
    validateattributes(scale.current_A_per_raw,{'numeric'}, ...
        {'real','scalar','finite','positive'});
end

% One common origin, but distinct timestamps for each acquisition channel.
t0 = raw.time_us(1);
seconds = @(us) (us-t0)*1e-6;
si = table(raw.sample_id,seconds(raw.time_us),seconds(raw.tx_time_us), ...
    seconds(raw.position_rx_time_us),seconds(raw.velocity_rx_time_us), ...
    scale.target_velocity_rad_s_per_raw*raw.target_velocity_raw, ...
    scale.position_rad_per_count*(raw.actual_position_raw-scale.position_zero_raw), ...
    scale.velocity_rad_s_per_raw*raw.actual_velocity_raw, ...
    logical(raw.feedback_valid), ...
    'VariableNames',{'sample_id','time_s','tx_time_s','position_rx_time_s', ...
    'velocity_rx_time_s','qd_ref_rad_s','q_rad','qd_rad_s','feedback_valid'});

si.current_rx_time_s = NaN(height(raw),1);
si.current_reported_A = NaN(height(raw),1);
if ismember('actual_current_raw',raw.Properties.VariableNames)
    si.current_rx_time_s = seconds(raw.current_rx_time_us);
    if isfield(scale,'current_A_per_raw')
        si.current_reported_A = raw.actual_current_raw*scale.current_A_per_raw;
    end
end

data.raw = raw;
data.si = si;
data.scale = scale;
data.time_origin_us = t0;
end
