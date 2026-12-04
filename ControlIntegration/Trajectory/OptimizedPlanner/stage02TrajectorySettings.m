function options = stage02TrajectorySettings()
%STAGE02TRAJECTORYSETTINGS Isolated trajectory configuration.
target = fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));
source = getenv('OPTIMIZED_TRAJECTORY_SOURCE_ROOT');
if isempty(source)
    source = fullfile(fileparts(target),'Simulation-ControlGP-trajectory-integration');
end
mode = string(getenv('OPTIMIZED_TRAJECTORY_MODE'));
if mode=="", mode = "optimized"; end
assert(ismember(mode,["legacy","optimized"]),'TrajectoryPlanner:InvalidMode','Select legacy or optimized mode.');
options = struct('mode',mode,'sourceRoot',string(source),'ContinuityThreshold_rad',.10, ...
    'Speed',.10,'Acceleration',.25,'Jerk',1,'PlanningPeriod',.05,'CommandPeriod',.002, ...
    'ArcLengthSpacing',.005,'Animate',false);
end
