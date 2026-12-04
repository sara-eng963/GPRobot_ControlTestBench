function checks = verifyStage02Startup(sourceRoot,evidence)
%VERIFYSTAGE02STARTUP Exercise actual initialization and compatibility variables.
here = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(fileparts(here)));
addpath(fullfile(root,'ControlIntegration'),'-begin');
oldMode = getenv('OPTIMIZED_TRAJECTORY_MODE');
oldRoot = getenv('OPTIMIZED_TRAJECTORY_SOURCE_ROOT');
restore = onCleanup(@() restoreEnvironment(oldMode,oldRoot));
setenv('OPTIMIZED_TRAJECTORY_MODE','');
setenv('OPTIMIZED_TRAJECTORY_SOURCE_ROOT',sourceRoot);
evalin('base','init_trajectory');
initial = evalin('base','trajectoryReference');
options = evalin('base','trajectoryPlanner');
defaultPass = options.mode=="optimized" && initial.validationStatus=="INACTIVE" && ~isfield(initial,'playback');
fixture = readmatrix(fullfile(evidence,'line-02-recorded.csv'),'NumHeaderLines',1);
Q = fixture(:,2:7).';
P = fixture(:,8:10).';
R = reshape(fixture(:,11:19).',3,3,[]);
priorResolution = which('candidateActiveInterval');
[ok,~] = plan_taught_trajectory(1,2,Q,P,R);
ref = evalin('base','trajectoryReference');
data = evalin('base','trajectoryData');
aliases = ok && isequal(data.tGlobal,ref.t.') && isequal(data.qPath,ref.q) && ...
    isequal(data.qDot,ref.qd) && isequal(data.qDDot,ref.qdd) && ...
    isequal(data.pPath,data.pDesired.') && isequal(data.TPath,ref.poseDesired) && ...
    isequal(data.segmentIndexPath,data.segmentIndex.') && isequal(ref.validation,data.validation);
[playQ,playV,playA] = evaluate_trajectory_reference(ref.t(end)/2);
scopedPlayback = strcmp(which('candidateActiveInterval'),priorResolution) && ...
    isequal(size(playQ),[6 1]) && all(isfinite([playQ;playV;playA]));
evalin('base','init_trajectory');
reset = evalin('base','trajectoryReference');
resetPass = reset.validationStatus=="INACTIVE" && ~isfield(reset,'playback') && ...
    isempty(evalin('base','trajectoryData'));
setenv('OPTIMIZED_TRAJECTORY_MODE','legacy');
evalin('base','init_trajectory');
opts = evalin('base','trajectoryPlanner');
checks = table(["Optimized startup default with inactive reference";"Published tracking aliases"; ...
    "Playback after restoring dependency path";"Initialization removes the last playable plan"; ...
    "Legacy startup override"], ...
    [defaultPass;aliases;scopedPlayback;resetPass;opts.mode=="legacy"],'VariableNames',{'Check','Passed'});
writetable(checks,fullfile(evidence,'startup-checks.csv'));
disp(checks);
assert(all(checks.Passed),'Stage02:Startup','A startup or compatibility check failed.');
end

function restoreEnvironment(mode,root)
setenv('OPTIMIZED_TRAJECTORY_MODE',mode);
setenv('OPTIMIZED_TRAJECTORY_SOURCE_ROOT',root);
end
