function [singleResult,campaign,records,options]=runPerformanceSyntheticDemo(folder,sourceRoot)
%RUNPERFORMANCESYNTHETICDEMO Produce an offline Dataset and separate reports.
arguments
    folder (1,1) string
    sourceRoot (1,1) string = ""
end
assert(~isfolder(folder),'PerformanceDemo:Exists','Choose a new synthetic output folder.');
mkdir(folder);
[dependency,manifest,root]=performanceAuditDependencies(sourceRoot);
target=fileparts(fileparts(fileparts(mfilename('fullpath'))));
options=struct('sourceRoot',root,'commandSpeed_m_s',.1,'cruiseTolerance_m_s',1e-8, ...
    'useProvisionalCatalogue',true,'saturationTolerance_rad_s',1e-10, ...
    'positionLimits_rad',repmat([-pi pi],6,1));
[t,s,sd,sdd,sddd,info]=sCurveTimeScaling(.1,.25,1,.05);
t=t(:); tEnd=t(end);
path=struct('type',"line",'startPoint',[0 0 0],'endPoint',[1 0 0]);
n=numel(t);
profile=struct('time',t,'length',1,'info',info,'progress',s(:),'speed',sd(:), ...
    'acceleration',sdd(:),'jerk',sddd(:));
pose=repmat(eye(4),1,1,n); pose(1,4,:)=reshape(s,1,1,[]);
plan=struct('profiles',profile,'path',path,'waypoints',[0 0 0;1 0 0], ...
    'poseDesired',pose,'t',t,'settings',struct('Speed',.1,'PlanningPeriod',.05), ...
    'stopIndices',[1;n],'segmentBoundaries_s',[0;tEnd]);
ref=struct('t',t,'q',zeros(6,n),'qd',zeros(6,n),'qdd',zeros(6,n), ...
    'edges',[0 tEnd],'stopIndices',[1;n],'segmentBoundaries_s',[0;tEnd], ...
    'profiles',profile,'poseDesired',pose,'validationStatus',"NUMERICAL_PASS", ...
    'playback',struct('knots',struct('t',single(t),'q',zeros(n,6,'single'),'v',zeros(n,6,'single'))));
start=.2; plannedEnd=start+tEnd; complete=plannedEnd+.3; observation=complete+1;
clock=unique([0;.1;start;start+t;(.24:.02:plannedEnd).';plannedEnd;complete;observation]);
options.settling=struct('searchStart_s',plannedEnd-.5,'band_m',.001,'tail_s',.5, ...
    'finalWindow_s',.2,'goal',[1 0 0]);
% Add native observation points throughout the steady terminal tail.
tail=(plannedEnd+.02:.02:observation).';
clock=unique([round([clock;tail],12);start;plannedEnd;complete;observation]);
closeToEvent=abs(clock-plannedEnd)<1e-11;
clock=unique([clock(~closeToEvent);plannedEnd]);
closeToEvent=abs(clock-complete)<1e-11;
clock=unique([clock(~closeToEvent);complete]);
refClock=min(tEnd,max(0,clock-start));
[p,~,vel]=continuousCartesianReference(plan,refClock);
rawStatus=ones(size(clock)); rawStatus(clock>=plannedEnd)=2; rawStatus(clock>=complete)=3;
mode=2*ones(size(clock)); ready=clock>=start;
options.welding=struct('windowKind',"planned",'seamNormal_base',[0 0 1], ...
    'axis_tool',[0 0 -1],'tipOffset_tool_m',[0 0 -.01], ...
    'surfaceVertices_base_m',[-1 -.2 -.1;2 -.2 -.1;2 .2 -.1;-1 .2 -.1], ...
    'targetWorkTravel_rad',[0 0]);
metadata=struct('targetRevision',string(getenv('PERFORMANCE_TARGET_REVISION')),'sourceRevision',string(manifest.sourceRevision), ...
    'plannerMode',"optimized",'source',"synthetic",'campaignKey',"m24-known-answer", ...
    'cartesianFrame',"base",'rotationConvention',"tcp_to_frame",'commandPeriod_s',.002,'planningPeriod_s',.05, ...
    'case',"synthetic line",'robot',"robot_ver2 labels, independent synthetic channels",'jointOrder',"Joint_"+(1:6), ...
    'electricalBoundary',"motor-terminal",'observationTail_s',1);
if metadata.targetRevision==""
    metadata.targetRevision=string(fileread(fullfile(target,'.git','HEAD')));
    metadata.targetRevision=strtrim(metadata.targetRevision);
    if startsWith(metadata.targetRevision,"ref: ")
        metadata.targetRevision=strtrim(string(fileread(fullfile(target,'.git',extractAfter(metadata.targetRevision,"ref: ")))));
    end
end
pair=struct('boundary',"motor-terminal",'pairID',"synthetic-six-drive-terminals");
metadata.signalMetadata=struct('joint_actuator_torque_Nm',struct('boundary',"joint"), ...
    'motor_terminal_voltage_V',pair,'motor_terminal_current_A',pair);
metadata.signalMetadata.motor_terminal_current_A.passiveSignVerified=true;
repeats=[.001 .001 .004];
records=cell(1,3);
for k=1:3
    ref.planID="synthetic-plan-"+k; plan.planID=ref.planID;
    snapshot=struct('trajectoryReference',ref,'trajectoryData',plan,'plannedWeldMask',true(n,1));
    meta=metadata; meta.trialID="m24-line-"+k; meta.repetition=k;
    ds=Simulink.SimulationData.Dataset;
    q=.1*clock.*ones(1,6);
    m=numel(clock);
    slower=unique([1:2:m,m]);
    ramp=[.95*p(:,1) repeats(k)*ones(m,1) zeros(m,1)];
    R=repmat([cosd(2) -sind(2) 0;sind(2) cosd(2) 0;0 0 1],1,1,m);
    ds=add(ds,'tcp_position_m',clock,ramp);
    ds=add(ds,'tcp_rotation',clock,R);
    ds=add(ds,'tcp_linear_velocity_m_s',clock,.95*vel);
    ds=add(ds,'joint_position_rad',clock,q);
    ds=add(ds,'joint_velocity_rad_s',clock(slower),.1*ones(numel(slower),6));
    ds=add(ds,'joint_acceleration_rad_s2',clock,zeros(m,6));
    ds=add(ds,'joint_position_command_rad',clock,q-.01);
    ds=add(ds,'joint_velocity_command_rad_s',clock,.09*ones(m,6));
    ds=add(ds,'joint_velocity_unlimited_rad_s',clock,.2*ones(m,6));
    ds=add(ds,'joint_nominal_position_rad',clock,zeros(m,6));
    ds=add(ds,'joint_nominal_velocity_rad_s',clock,zeros(m,6));
    ds=add(ds,'joint_nominal_acceleration_rad_s2',clock,zeros(m,6));
    ds=add(ds,'joint_actuator_torque_Nm',clock,2*ones(m,6));
    ds=add(ds,'motor_terminal_voltage_V',clock,10*ones(m,6));
    ds=add(ds,'motor_terminal_current_A',clock(slower),.5*ones(numel(slower),6));
    ds=add(ds,'reference_time_s',clock,refClock);
    ds=add(ds,'effective_mode',clock,mode);
    ds=add(ds,'requested_mode',clock,mode);
    ds=add(ds,'approach_ready',clock,double(ready));
    ds=add(ds,'play_allowed',clock,ones(m,1));
    ds=add(ds,'settling_status',clock,rawStatus);
    ds=add(ds,'stop_requested',clock,double(rawStatus>=3));
    records{k}=capturePerformanceTrial(ds,snapshot,meta);
    if k==1, save(fullfile(folder,'synthetic-dataset.mat'),'ds','snapshot','meta'); end
end
[singleResult,~]=evaluatePerformanceTrial(records{1},options,fullfile(folder,'trial'));
campaignOptions=struct('path',path,'stations_m',[.25;.5;.75], ...
    'stationRotations',repmat(eye(3),1,1,3),'commandedPosition_m',[1 0 0], ...
    'commandedRotation',eye(3));
campaign=evaluatePerformanceCampaign(records,options,campaignOptions,fullfile(folder,'campaign'));
end

function ds=add(ds,name,t,x)
s=Simulink.SimulationData.Signal;
s.Name=char(name);
s.Values=timeseries(x,t);
ds=ds.addElement(s,char(name));
end
