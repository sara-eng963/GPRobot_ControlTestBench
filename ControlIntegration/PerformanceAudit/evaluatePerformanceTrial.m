function [result,aligned]=evaluatePerformanceTrial(record,options,folder)
%EVALUATEPERFORMANCETRIAL Evaluate an offline record using the pinned library.
arguments
    record (1,1) struct
    options (1,1) struct = struct()
    folder (1,1) string = ""
end
source="";
if isfield(options,'sourceRoot'), source=string(options.sourceRoot); end
[dependency,manifest,root]=performanceAuditDependencies(source);
assert(string(record.trial.sourceRevision)==string(manifest.sourceRevision), ...
    'PerformanceEvaluation:SourceMismatch','Trial source revision does not match the verified library pin.');
aligned=alignPerformanceTrial(record,options);
if isfield(options,'useProvisionalCatalogue') && options.useProvisionalCatalogue && ~isfield(options,'velocityRating')
    limits=jsondecode(fileread(fullfile(root,'Final_Architecture','motor_models','jointVelocityLimits.json')));
    assert(isfield(record.trial,'jointOrder') && ...
        isequal(string(record.trial.jointOrder(:)),string(limits.jointOrder(:))), ...
        'PerformanceEvaluation:JointOrder','Catalogue data require confirmed canonical joint order.');
    options.velocityRating=struct('values',limits.upperActuatorOutputVelocity_rpm(:).'*2*pi/60, ...
        'source',limits.source,'status',limits.validationStatus);
end
result=pe.evaluateTrial(aligned,options);
if folder~=""
    pe.exportEvaluation(result,folder,aligned);
    record.execution=aligned.execution;
    save(fullfile(folder,'trial-record.mat'),'record');
end
end
