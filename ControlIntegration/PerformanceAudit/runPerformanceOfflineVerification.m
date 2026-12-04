function checks=runPerformanceOfflineVerification(folder,sourceRoot)
%RUNPERFORMANCEOFFLINEVERIFICATION Run new metrics and Dataset known-answer tests.
arguments
    folder (1,1) string
    sourceRoot (1,1) string = ""
end
assert(strcmp(version('-release'),'2025b'),'Use MATLAB R2025b.');
assert(~isfolder(folder),'PerformanceVerification:Exists','Choose a new output folder.');
mkdir(folder);
[dependencies,~,root]=performanceAuditDependencies(sourceRoot);
run_metric_verification(fullfile(folder,'known-answer.csv'));
[single,campaign,records,options]=runPerformanceSyntheticDemo(fullfile(folder,'demo'),root);
record=records{1};
definitions={ ...
    'I01',@() trialReport(single,campaign,folder); ...
    'I02',@() continuousAlignment(); ...
    'I03',@() discreteDuplicates(); ...
    'I04',@() conflictingContinuous(); ...
    'I05',@() gaps(); ...
    'I06',@() orientations(); ...
    'I07',@() resets(record); ...
    'I08',@() timeout(record); ...
    'I09',@() cannotInferCompletion(record); ...
    'I10',@() missingOptional(record,options); ...
    'I11',@() unconfirmedFrame(record); ...
    'I12',@() mismatchedElectric(record,options); ...
    'I13',@() selectedCommandLayers(record,options); ...
    'I14',@() rejectedPlan(record); ...
    'I15',@() badSnapshotIdentity(folder); ...
    'I16',@() emptyDataset(folder); ...
    'I17',@() gapCoverage(record); ...
    'I18',@() worldFrame(record); ...
    'I19',@() idleReplay(record)};
rows=repmat(struct('ID',"",'Passed',false,'Message',""),size(definitions,1),1);
for k=1:size(definitions,1)
    rows(k).ID=string(definitions{k,1});
    try
        definitions{k,2}();
        rows(k).Passed=true;
    catch failure
        rows(k).Message=string(failure.message);
        fprintf(2,'%s %s\n',rows(k).ID,getReport(failure,'basic','hyperlinks','off'));
    end
end
checks=struct2table(rows);
writetable(checks,fullfile(folder,'adapter-checks.csv'));
disp(checks(:,{'ID','Passed'}));
assert(all(checks.Passed),'PerformanceVerification:Failed','Some offline checks failed.');
end

function trialReport(s,c,folder)
near(s.path.rms,1);
near(s.rotation.rms,2);
near(s.cruise.AV_pct,-5);
near(s.pose.plannedEndToCompletion_s,.3);
near(s.pose.endpointError_mm,sqrt(2501));
near(s.pose.overshoot_mm,0);
near(s.welding.ctwd.mean,90);
near([c.path.ATp_mm c.path.RTp_mm],[2 4/3+sqrt(3)]);
near([c.velocity.AV_pct c.velocity.RV_pct c.velocity.FV_mm_s],[-5 0 0]);
assert(s.execution.status=="complete" && any(s.execution.approach) && any(s.execution.settling) && ...
    any(s.execution.postCompletion) && ~isfield(s.execution,'welding'));
paths=["trial/metrics.csv","trial/metric-availability.csv","trial/signal-coverage.csv","trial/evaluation.mat", ...
    "trial/trial-record.mat","trial/trial-path.png","trial/execution-events.csv", ...
    "campaign/metrics.csv","campaign/evaluation.mat","campaign/campaign-path.png"];
assert(all(isfile(fullfile(folder,'demo',paths))));
end

function continuousAlignment()
[x,ok]=alignPerformanceSignal(ch([0;2;4],[0;4;8],"continuous"),[0;1;3;4]);
assert(all(ok)); near(x,[0;2;6;8]);
[x,ok]=alignPerformanceSignal(ch([0;2;4],[0;4;8],"discrete"),[0;1;3;4]);
assert(all(ok)); near(x,[0;0;4;8]);
end

function discreteDuplicates()
a=ch([0;1;1;2],[0;4;5;6],"discrete");
a.provenance.orderedDuplicates=true;
[x,ok]=alignPerformanceSignal(a,[0;1;1.5;2]);
assert(all(ok)); near(x,[0;5;5;6]);
a.provenance.orderedDuplicates=false;
[~,ok]=alignPerformanceSignal(a,[0;1;1.5;2]);
assert(isequal(ok,[true;false;false;true]));
end

function conflictingContinuous()
a=ch([0;1;1;2],[0;2;3;4],"continuous");
[~,v,~,b]=alignPerformanceSignal(a,[0;.5;1;1.5;2]);
assert(isequal(v,[true;false;false;false;true]) && b.conflictingDuplicates==1);
a.values(3)=a.values(2);
[x,v]=alignPerformanceSignal(a,[0;.5;1;1.5;2]); assert(all(v)); near(x,[0;1;2;3;4]);
end

function gaps()
a=ch([0;1;4;5],[0;1;4;5],"continuous");
a.provenance.maxGap_s=1.1;
[x,v]=alignPerformanceSignal(a,[-1;0;.5;2;4;5;6]);
assert(isequal(v,[false;true;true;false;true;true;false]));
near(x(v),[0;.5;4;5]);
end

function orientations()
y=cat(3,eye(3),[0 -1 0;1 0 0;0 0 1]);
[x,v]=alignPerformanceSignal(ch([0;1],y,"rotation"),[0;.5;1]);
assert(all(v)); near(x(:,:,2),[sqrt(.5) -sqrt(.5) 0;sqrt(.5) sqrt(.5) 0;0 0 1]);
y(:,:,2)=diag([-1 1 1]);
[~,v,~,s]=alignPerformanceSignal(ch([0;1],y,"rotation"),[0;.5;1]);
assert(isequal(v,[true;false;false]) && s.invalidRotations==1);
y(:,:,2)=diag([-1 -1 1]);
[~,v,~,s]=alignPerformanceSignal(ch([0;1],y,"rotation"),[0;.5;1]);
assert(isequal(v,[true;false;true]) && s.ambiguousRotations==1);
end

function resets(record)
record=short(record,[0;1;2;0;1;2],[1;1;1;1;1;1],2*ones(6,1));
reject(@()alignPerformanceTrial(record),'PerformanceAlignment:MultipleEpisodes');
d=alignPerformanceTrial(record,struct('episodeIndex',2));
near(d.t,[3;4;5]);
end

function timeout(record)
record=short(record,[0;1;2;2;0;0],[1;1;2;4;1;1],[2;2;2;0;0;0]);
d=alignPerformanceTrial(record);
assert(d.execution.status=="timeout" && isnan(d.execution.completion_s));
near(d.execution.timeout_s,3);
assert(isequal(d.execution.postTimeout,[false;false;false;false;true;true]));
end

function cannotInferCompletion(record)
stop=record.reference.trajectoryReference.t(end);
record=short(record,[0;stop;stop;stop;stop;stop],[1;2;2;2;2;2],2*ones(6,1));
d=alignPerformanceTrial(record);
assert(d.execution.status=="incomplete" && isnan(d.execution.completion_s));
end

function missingOptional(record,options)
record.signals=rmfield(record.signals,{'motor_terminal_voltage_V','motor_terminal_current_A','tcp_linear_velocity_m_s'});
record.availability.Status(ismember(record.availability.Name,["motor_terminal_voltage_V","motor_terminal_current_A","tcp_linear_velocity_m_s"]))="unavailable";
r=evaluatePerformanceTrial(record,options);
assert(r.cruise.status=="unavailable" && ~isfield(r.joints,'electrical'));
out=pe.metricTable(r);
row=out.Metric=="electrical net energy";
assert(any(row) && all(out.Status(row)=="unavailable") && all(isnan(out.Value(row))));
end

function unconfirmedFrame(record)
record.trial=rmfield(record.trial,'cartesianFrame');
d=alignPerformanceTrial(record);
assert(~isfield(d,'pActual') && any(d.coverage.Reason=="Source-to-base frame was not specified"));
end

function mismatchedElectric(record,options)
record.signals.motor_terminal_current_A.provenance.pairID="anotherDrive";
r=evaluatePerformanceTrial(record,options);
assert(~isfield(r.joints,'electrical') && isfield(r.joints,'mechanical'));
end

function selectedCommandLayers(record,options)
[r,d]=evaluatePerformanceTrial(record,options);
selected=d.execution.executing;
assert(all(d.qNominal(selected,:)==0,'all') && ...
    ~isequal(d.qdUnlimited(selected,:),d.qdCommand(selected,:)) && ...
    ~isequal(d.qdCommand(selected,:),d.qdActual(selected,:)) && all(d.qdCommand(selected,:)==.09,'all'));
near(r.joints.position.rms,.01*ones(1,6));
near(r.joints.velocity.rms,.01*ones(1,6));
near(r.joints.saturation.peakDifference_rad_s,.11*ones(1,6));
near(r.joints.mechanical.peakPower_W,.2*ones(1,6));
near(r.joints.electrical.peakPower_W,5*ones(1,6));
end

function rejectedPlan(record)
record.reference.trajectoryReference.validationStatus="REJECTED";
d=alignPerformanceTrial(record);
assert(d.referenceStatus=="unavailable" && ~isfield(d,'pDesired'));
end

function badSnapshotIdentity(folder)
contents=load(fullfile(folder,'demo','synthetic-dataset.mat'),'ds','snapshot','meta');
contents.snapshot.trajectoryData.planID="another-plan";
reject(@()capturePerformanceTrial(contents.ds,contents.snapshot,contents.meta),'PerformanceCapture:PlanIdentity');
end

function emptyDataset(folder)
contents=load(fullfile(folder,'demo','synthetic-dataset.mat'),'snapshot','meta');
record=capturePerformanceTrial(Simulink.SimulationData.Dataset,contents.snapshot,contents.meta);
assert(all(record.availability.Status=="unavailable"));
reject(@()alignPerformanceTrial(record),'PerformanceAlignment:NoSignals');
end

function gapCoverage(record)
record=short(record,[0;1;2;3;4;5],ones(6,1),2*ones(6,1));
record.signals.tcp_position_m=ch([0;1;4;5],[0 0 0;.1 0 0;.4 0 0;.5 0 0],"continuous");
record.signals.tcp_position_m.provenance.maxGap_s=1.1;
d=alignPerformanceTrial(record);
r=pe.evaluateTrial(d);
assert(r.path.progressStatus=="unavailable");
near(r.path.duration_s,2);
end

function worldFrame(record)
record=short(record,[0;1;2;3;4;5],ones(6,1),2*ones(6,1));
record.trial.cartesianFrame="world";
record.trial.T_base_world=[0 -1 0 1;1 0 0 2;0 0 1 3;0 0 0 1];
record.signals.tcp_rotation=ch((0:5)',repmat(eye(3),1,1,6),"rotation");
d=alignPerformanceTrial(record);
near(d.pActual(6,:),[1 2.5 3]);
near(d.RActual(:,:,6),[0 -1 0;1 0 0;0 0 1]);
end

function idleReplay(record)
record=short(record,[0;1;2;0;0;1],[1;1;2;1;1;1],[2;2;2;0;2;2]);
record.signals.approach_ready.values=[1;1;1;0;0;1];
reject(@()alignPerformanceTrial(record),'PerformanceAlignment:MultipleEpisodes');
d=alignPerformanceTrial(record,struct('episodeIndex',2));
near(d.t,[3;4;5]);
assert(d.execution.approach(2) && d.execution.executing(3));
end

function r=short(r,clock,status,effective)
t=(0:5)';
r.signals=struct('tcp_position_m',ch(t,[t*.1 zeros(6,2)],"continuous"), ...
    'reference_time_s',ch(t,clock,"discrete"),'settling_status',ch(t,status,"discrete"), ...
    'requested_mode',ch(t,2*ones(6,1),"discrete"),'effective_mode',ch(t,effective,"discrete"), ...
    'approach_ready',ch(t,ones(6,1),"discrete"),'stop_requested',ch(t,double(status>=3),"discrete"));
end

function s=ch(t,x,kind)
s=struct('t_s',t,'values',x,'kind',kind,'provenance',struct());
end

function reject(f,id)
try
    f();
catch failure
    if strcmp(failure.identifier,id), return; end
    rethrow(failure)
end
error('PerformanceVerification:ExpectedFailure','Expected %s.',id);
end

function near(actual,expected)
assert(isequal(size(actual),size(expected)) && all(abs(actual-expected)<1e-6,'all'), ...
    'PerformanceVerification:KnownAnswer','Expected %s; found %s.',mat2str(expected,12),mat2str(actual,12));
end
