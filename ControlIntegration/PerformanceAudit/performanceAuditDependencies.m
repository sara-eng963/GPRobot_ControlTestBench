function [cleanup,manifest,sourceRoot]=performanceAuditDependencies(sourceRoot)
%PERFORMANCEAUDITDEPENDENCIES Scope the existing pinned dependency mechanism.
arguments
    sourceRoot (1,1) string = ""
end
here=fileparts(mfilename('fullpath'));
target=fileparts(fileparts(here));
planner=fullfile(target,'ControlIntegration','Trajectory','OptimizedPlanner');
if sourceRoot=="", sourceRoot=string(getenv('OPTIMIZED_TRAJECTORY_SOURCE_ROOT')); end
if sourceRoot=="", sourceRoot=string(fullfile(fileparts(target),'Simulation-ControlGP-trajectory-integration')); end
oldPath=path;
binding=[];
cleanup=onCleanup(@restore);
addpath(planner,'-begin');
manifest=jsondecode(fileread(fullfile(planner,'dependency-manifest.json')));
binding=openStage01Dependencies(sourceRoot);

    function restore()
        binding=[];
        path(oldPath);
    end
end
