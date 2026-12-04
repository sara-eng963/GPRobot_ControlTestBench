function outcome = verifyStage02ModelUpdate(evidence)
%VERIFYSTAGE02MODELUPDATE Update the trajectory subsystem and its host without saving.
here = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(fileparts(here)));
integration = fullfile(root,'ControlIntegration');
addpath(integration,'-begin');
names = ["TrajectoryExecution";"FullSystem_Electrical_Testbench"];
files = [fullfile(integration,'Models',names(1)+".slx");fullfile(integration,names(2)+".slx")];
status = strings(2,1);
reason = strings(2,1);
[status(1),reason(1)] = updateModel(names(1),files(1),"init_trajectory");
[status(2),reason(2)] = updateModel(names(2),files(2),"init_fullsystem");
outcome = table(names,status,reason,'VariableNames',{'Model','UpdateStatus','Message'});
writetable(outcome,fullfile(evidence,'simulink-update.csv'));
disp(outcome);
end

function [status,reason] = updateModel(name,file,initializer)
status = "PASS";
reason = "";
try
    evalin('base',initializer);
    fprintf('Loading %s for a read-only model update.\n',name);
    load_system(file);
    closeModel = onCleanup(@() close_system(name,0));
    fprintf('Updating %s.\n',name);
    set_param(name,'SimulationCommand','update');
catch failure
    status = "BLOCKED";
    reason = string(getReport(failure,'basic','hyperlinks','off'));
    fprintf(2,'%s\n',reason);
end
end
