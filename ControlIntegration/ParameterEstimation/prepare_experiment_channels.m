function data = prepare_experiment_channels(data)
% Build estimation-channel views of imported, SI-converted experiment data.
% No interpolation, filtering, sorting, or replacement of missing values.
% Source tables and scaling metadata are preserved. Time values represent
% recorded controller TX/RX events, not verified drive-internal sample times.

s = data.si;
n = height(s);
validFeedback = s.feedback_valid;

% A scheduled command without a recorded TX event is not a timed command.
data.channels.command = make_channel(s.sample_id,s.tx_time_s, ...
    s.qd_ref_rad_s,true(n,1),'rad/s','controller TX');

% The importer defines feedback_valid as a combined position/velocity flag.
% Conservatively exclude flagged rows from both mechanical channels.
data.channels.position = make_channel(s.sample_id,s.position_rx_time_s, ...
    s.q_rad,validFeedback,'rad','controller RX');
data.channels.velocity = make_channel(s.sample_id,s.velocity_rx_time_s, ...
    s.qd_rad_s,validFeedback,'rad/s','controller RX');

% Current has independent reception timing. The motion feedback flag is
% not a current validity flag. No current scale => no usable SI current.
data.channels.current = make_channel(s.sample_id,s.current_rx_time_s, ...
    s.current_reported_A,true(n,1),'A','controller RX');
end

function ch = make_channel(id,t,y,allowed,unit,timeSource)
% Separate actual available observations from estimator-eligible samples.
recorded = isfinite(t);
available = recorded & isfinite(y);
keep = available & allowed;

ch.sample_id = id(keep);
ch.time_s = t(keep);
ch.value = y(keep);
ch.unit = unit;
ch.time_source = timeSource;

ch.stats.total_rows = numel(id);
ch.stats.recorded_events = nnz(recorded);
ch.stats.missing_timestamp_rows = nnz(~recorded);
ch.stats.unavailable_si_rows = nnz(recorded & ~isfinite(y));
ch.stats.excluded_flagged_rows = nnz(available & ~allowed);
ch.stats.usable_samples = nnz(keep);

% Intervals between retained events, not estimates of the drive's internal
% sampling period. Missing/rejected observations can enlarge these gaps.
dt = diff(ch.time_s);
ch.stats.min_interval_s = NaN;
ch.stats.median_interval_s = NaN;
ch.stats.max_interval_s = NaN;
if ~isempty(dt)
    ch.stats.min_interval_s = min(dt);
    ch.stats.median_interval_s = median(dt);
    ch.stats.max_interval_s = max(dt);
end
end
