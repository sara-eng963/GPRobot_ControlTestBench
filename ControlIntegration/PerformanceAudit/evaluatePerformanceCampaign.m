function [result,trials]=evaluatePerformanceCampaign(records,trialOptions,campaignOptions,folder)
%EVALUATEPERFORMANCECAMPAIGN Compare separate repetitions with a declared condition key.
arguments
    records (1,:) cell
    trialOptions (1,1) struct
    campaignOptions (1,1) struct
    folder (1,1) string = ""
end
assert(numel(records)>=2,'PerformanceCampaign:Count','Provide at least two independent repetitions.');
first=records{1}.trial;
assert(isfield(first,'campaignKey') && strlength(string(first.campaignKey))>0, ...
    'PerformanceCampaign:Condition','Provide a declared comparable campaignKey in each record.');
ids=strings(size(records));
trials=cell(size(records));
paths=cell(size(records));
for k=1:numel(records)
    trial=records{k}.trial;
    assert(isfield(trial,'campaignKey') && string(trial.campaignKey)==string(first.campaignKey) && ...
        string(trial.sourceRevision)==string(first.sourceRevision) && ...
        string(trial.targetRevision)==string(first.targetRevision) && ...
        string(trial.plannerMode)==string(first.plannerMode), ...
        'PerformanceCampaign:Condition','Trial revisions, mode or declared test conditions differ.');
    ids(k)=string(trial.trialID);
    [trials{k},d]=evaluatePerformanceTrial(records{k},trialOptions);
    if isfield(d,'path'), paths{k}=d.path; end
end
assert(numel(unique(ids))==numel(ids),'PerformanceCampaign:RepeatedID','Each repetition needs a unique trial ID.');
if isfield(campaignOptions,'path')
    assert(all(cellfun(@(p) isequaln(p,campaignOptions.path),paths)), ...
        'PerformanceCampaign:Path','Campaign station geometry must match all trial snapshots.');
end
source="";
if isfield(trialOptions,'sourceRoot'), source=string(trialOptions.sourceRoot); end
dependency=performanceAuditDependencies(source);
result=pe.evaluateCampaign(trials,campaignOptions);
result.trialIDs=ids; result.campaignKey=string(first.campaignKey);
if folder~="", pe.exportEvaluation(result,folder,struct('trialIDs',ids,'sourceRevision',first.sourceRevision)); end
end
