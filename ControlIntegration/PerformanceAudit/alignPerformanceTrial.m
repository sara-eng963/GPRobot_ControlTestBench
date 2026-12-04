function d=alignPerformanceTrial(record,options)
%ALIGNPERFORMANCETRIAL Build an offline analysis episode without synthesizing logs.
arguments
    record (1,1) struct
    options (1,1) struct = struct()
end
signals=record.signals;
names=fieldnames(signals);
assert(~isempty(names),'PerformanceAlignment:NoSignals','Trial has no captured signals.');
master="tcp_position_m";
if ~isfield(signals,master)
    if isfield(signals,'reference_time_s'), master="reference_time_s"; else, master=string(names{1}); end
end
observation=unique(signals.(master).t_s);
assert(numel(observation)>=2,'PerformanceAlignment:ShortTrial','The time grid needs at least two samples.');
grid=observation;
events=["effective_mode","requested_mode","approach_ready","settling_status","stop_requested", ...
    "execution_fault","welding_active","reference_time_s","play_allowed"];
for k=1:numel(names)
    s=signals.(names{k});
    native=unique(s.t_s);
    if numel(native)<2, continue; end
    h=diff(native);
    if isfield(s.provenance,'maxGap_s'), limit=s.provenance.maxGap_s; else, limit=3*median(h); end
    large=h>limit+1e-12;
    additions=native(find(large))+h(large)/2; %#ok<FNDSB>
    if ismember(names{k},events), additions=[additions;native]; end %#ok<AGROW>
    grid=[grid;additions(additions>=observation(1)&additions<=observation(end))]; %#ok<AGROW>
end
grid=unique(grid);
if isfield(options,'episodeWindow_s')
    window=options.episodeWindow_s;
    assert(numel(window)==2 && all(isfinite(window)) && window(1)<window(2), ...
        'PerformanceAlignment:EpisodeWindow','Expected an increasing observation window.');
    grid=grid(grid>=window(1)&grid<=window(2));
end
assert(numel(grid)>=2,'PerformanceAlignment:ShortTrial','The selected observation window is empty.');
a=struct(); valid=struct(); details=struct(); reasons=struct();
for k=1:numel(names)
    name=names{k};
    [a.(name),valid.(name),reasons.(name),details.(name)]=alignPerformanceSignal(signals.(name),grid);
end
select=episode(a,grid,options);
t=grid(select);
assert(numel(t)>=2,'PerformanceAlignment:ShortTrial','The selected reference episode is too short.');
coverage=record.availability;
coverage.ValidSamples=zeros(height(coverage),1);
coverage.ValidIntervals_s=zeros(height(coverage),1);
coverage.ConflictingDuplicates=zeros(height(coverage),1);
coverage.InvalidRotations=zeros(height(coverage),1);
coverage.AmbiguousRotations=zeros(height(coverage),1);
coverage.GapLimit_s=nan(height(coverage),1);
coverage.GapPolicy=strings(height(coverage),1);
for k=1:numel(names)
    key=names{k};
    channel=a.(key);
    if signals.(key).kind=="rotation", a.(key)=channel(:,:,select); else, a.(key)=channel(select,:); end
    keep=valid.(key)(select);
    valid.(key)=keep;
    row=coverage.Name==string(key);
    coverage.ValidSamples(row)=nnz(keep);
    dt=diff(t);
    coverage.ValidIntervals_s(row)=sum(dt(keep(1:end-1)&keep(2:end)));
    coverage.ConflictingDuplicates(row)=details.(key).conflictingDuplicates;
    coverage.InvalidRotations(row)=details.(key).invalidRotations;
    coverage.AmbiguousRotations(row)=details.(key).ambiguousRotations;
    coverage.GapLimit_s(row)=details.(key).maxGap_s;
    coverage.GapPolicy(row)=details.(key).gapPolicy;
    if all(keep)
        coverage.Status(row)="available";
        coverage.Reason(row)="";
    else
        if any(keep), coverage.Status(row)="partial"; else, coverage.Status(row)="unavailable"; end
        coverage.Reason(row)=reasons.(key);
    end
end
d=struct('t',t,'trial',record.trial,'signals',a,'coverage',coverage);
d.execution=execution(a,t);
[d,frameReason]=cartesian(d,a,record.trial);
if frameReason~=""
    affected=ismember(d.coverage.Name,["tcp_position_m","tcp_rotation","tcp_linear_velocity_m_s","tcp_angular_velocity_rad_s"]) & ...
        d.coverage.Status~="unavailable";
    d.coverage.Status(affected)="unavailable";
    d.coverage.Reason(affected)=frameReason;
end
d=reference(d,record.reference);
pairs={ 'joint_position_rad','qActual'; 'joint_velocity_rad_s','qdActual'; ...
    'joint_acceleration_rad_s2','qddActual'; 'joint_position_command_rad','qCommand'; ...
    'joint_velocity_command_rad_s','qdCommand'; 'joint_velocity_unlimited_rad_s','qdUnlimited'; ...
    'joint_nominal_position_rad','qNominal'; 'joint_nominal_velocity_rad_s','qdNominal'; ...
    'joint_nominal_acceleration_rad_s2','qddNominal'};
for k=1:size(pairs,1)
    if usable(a,pairs{k,1}), d.(pairs{k,2})=a.(pairs{k,1}); end
end
torque=["joint_actuator_torque_Nm","gearbox_torque_to_plant_Nm"];
for n=torque
    if usable(a,n)
        d.torque=a.(n); d.torqueSource=n;
        if hasBoundary(signals,n,"joint")
            d.torqueBoundary="joint"; d.jointVelocityBoundary="joint";
        end
        break
    end
end
if isfield(record.trial,'electricalBoundary')
    expected=string(record.trial.electricalBoundary);
    voltage="dc_bus_voltage_V"; current="dc_bus_current_A";
    if expected=="motor-terminal", voltage="motor_terminal_voltage_V"; current="motor_terminal_current_A"; end
    if ismember(expected,["motor-terminal","dc-bus"]) && usable(a,voltage) && usable(a,current) && ...
            hasBoundary(signals,voltage,expected) && hasBoundary(signals,current,expected)
        pv=signals.(voltage).provenance; pi=signals.(current).provenance;
        if isfield(pv,'pairID') && isfield(pi,'pairID') && strlength(string(pv.pairID))>0 && ...
                isequal(string(pv.pairID),string(pi.pairID)) && ...
                isfield(pi,'passiveSignVerified') && isequal(pi.passiveSignVerified,true)
            d.voltage=a.(voltage); d.current=a.(current);
            d.voltageBoundary=expected; d.currentBoundary=expected;
        end
    end
end
end

function yes=usable(s,key)
yes=isfield(s,key) && any(isfinite(s.(key)),'all');
end

function yes=hasBoundary(s,key,expected)
yes=isfield(s,key) && isfield(s.(key).provenance,'boundary') && ...
    isequal(string(s.(key).provenance.boundary),expected);
end

function select=episode(a,t,options)
select=true(size(t));
if ~isfield(a,'reference_time_s'), return; end
r=a.reference_time_s;
ready=column(a,'approach_ready',t);
mode=column(a,'effective_mode',t);
status=column(a,'settling_status',t);
seen=find(isfinite(r));
if numel(seen)<2, return; end
reset=seen(find(diff(r(seen))<-1e-8)+1);
eligible=mode==2 & ready==1 & status==1 & isfinite(r);
replay=zeros(0,1);
for k=1:numel(reset)
    finish=numel(t);
    if k<numel(reset), finish=reset(k+1)-1; end
    if any(eligible(1:reset(k)-1)) && any(eligible(reset(k):finish))
        replay(end+1,1)=reset(k); %#ok<AGROW>
    end
end
if isempty(replay), return; end
assert(isfield(options,'episodeIndex'),'PerformanceAlignment:MultipleEpisodes', ...
    'Reference resets during execution require an explicit episodeIndex or episodeWindow_s.');
idx=options.episodeIndex;
edges=[1;replay;numel(t)+1];
assert(isscalar(idx) && idx==fix(idx) && idx>=1 && idx<numel(edges), ...
    'PerformanceAlignment:EpisodeIndex','Requested episode does not exist.');
select(:)=false; select(edges(idx):edges(idx+1)-1)=true;
end

function e=execution(a,t)
mode=column(a,'effective_mode',t);
ready=column(a,'approach_ready',t);
raw=column(a,'settling_status',t);
requested=column(a,'requested_mode',t);
stop=column(a,'stop_requested',t);
fault=column(a,'execution_fault',t);
play=column(a,'play_allowed',t);
eligible=mode==2&ready==1;
previous=[false;eligible(1:end-1)];
terminal=(raw==3|raw==4)&(eligible|(previous&(requested==2|fault==1)));
if isfield(a,'stop_requested'), terminal=terminal&stop==1; end
finish=find(terminal,1);
e=struct('status',"unknown",'completion_s',NaN,'timeout_s',NaN,'plannedEnd_s',NaN, ...
    'terminalEvidence',"No observed terminal transition",'rawStatus',raw,'effectiveMode',mode);
e.approach=mode==2 & ready==0;
if isfield(a,'play_allowed'), e.approach=e.approach&play==1; end
e.executing=eligible & raw==1;
e.settling=eligible & raw==2;
e.postCompletion=false(size(t)); e.postTimeout=false(size(t));
if ~isempty(finish)
    e.executing(finish:end)=false; e.settling(finish:end)=false;
    if raw(finish)==3
        e.status="complete"; e.completion_s=t(finish); e.postCompletion=t>t(finish);
    else
        e.status="timeout"; e.timeout_s=t(finish); e.postTimeout=t>t(finish);
    end
    e.terminalEvidence="Logged settling transition";
    if isfield(a,'stop_requested'), e.terminalEvidence="Logged settling and stop request"; end
elseif any(fault==1)
    e.status="fault";
elseif any(e.executing|e.settling|e.approach)
    e.status="incomplete";
end
if isfield(a,'welding_active')
    e.welding=a.welding_active==1;
    e.weldingKnown=isfinite(a.welding_active);
end
end

function x=column(a,key,t)
x=nan(size(t));
if isfield(a,key), x=a.(key); end
end

function [d,reason]=cartesian(d,a,meta)
reason="Source-to-base frame was not specified";
if ~isfield(meta,'cartesianFrame'), return; end
frame=string(meta.cartesianFrame);
orientation=eye(3); origin=zeros(1,3);
if frame=="world" && isfield(meta,'T_base_world')
    T=meta.T_base_world;
    assert(isequal(size(T),[4 4]) && all(isfinite(T),'all') && isequal(T(4,:),[0 0 0 1]), ...
        'PerformanceAlignment:Frame','Rigid world-to-base transform required.');
    orientation=T(1:3,1:3); pe.rotationError(orientation,orientation,1);
    origin=T(1:3,4).';
elseif frame~="base"
    return
end
reason="";
if usable(a,'tcp_position_m'), d.pActual=a.tcp_position_m*orientation.'+origin; end
if usable(a,'tcp_linear_velocity_m_s'), d.vActual=a.tcp_linear_velocity_m_s*orientation.'; end
if usable(a,'tcp_angular_velocity_rad_s'), d.omegaActual=a.tcp_angular_velocity_rad_s*orientation.'; end
if usable(a,'tcp_rotation')
    if isfield(meta,'rotationConvention') && ismember(string(meta.rotationConvention),["tcp_to_frame","frame_to_tcp"])
        R=a.tcp_rotation;
        if string(meta.rotationConvention)=="frame_to_tcp", R=permute(R,[2 1 3]); end
        d.RActual=pagemtimes(orientation,R);
    else
        row=d.coverage.Name=="tcp_rotation";
        d.coverage.Status(row)="unavailable";
        d.coverage.Reason(row)="Source rotation convention was not supplied";
    end
end
end

function d=reference(d,snapshot)
ref=snapshot.trajectoryReference;
plan=snapshot.trajectoryData;
d.referenceStatus="unavailable";
d.referenceReason="Continuous geometry, reference time and a matching accepted snapshot are required";
if isfield(ref,'validation') && isstruct(ref.validation)
    d.plannerValidation=ref.validation;
    if isfield(ref,'validationStatus'), d.plannerValidation.status=string(ref.validationStatus); end
end
if isfield(ref,'playback'), d.hermiteKnots=ref.playback.knots; end
if ~isstruct(plan) || ~all(isfield(plan,{'profiles','poseDesired','path'})) || ~isfield(d.signals,'reference_time_s')
    return
end
if isfield(ref,'validationStatus') && ismember(string(ref.validationStatus),["REJECTED","INACTIVE"]), return; end
clamped=d.signals.reference_time_s;
finishTime=ref.t(end);
range=isfinite(clamped)&clamped>=0&clamped<=finishTime;
hold=d.execution.postCompletion & d.execution.effectiveMode==2 & abs(clamped-finishTime)<=1e-10;
use=range&(d.execution.executing|d.execution.settling|hold);
t=d.t;
planned=find(range & abs(clamped-finishTime)<=1e-10 & ...
    (d.execution.settling|d.execution.rawStatus==3|d.execution.rawStatus==4),1);
if ~isempty(planned), d.execution.plannedEnd_s=t(planned); end
n=numel(t);
d.path=plan.path;
d.pDesired=nan(n,3); d.RDesired=nan(3,3,n); d.vDesired=nan(n,3);
if any(use)
    [p,R,v]=continuousCartesianReference(plan,clamped(use));
    d.pDesired(use,:)=p;
    d.RDesired(:,:,use)=R;
    d.vDesired(use,:)=v;
    d.referenceStatus="available"; d.referenceReason="";
end
if isfield(snapshot,'plannedWeldMask')
    mask=snapshot.plannedWeldMask;
    assert(islogical(mask) && numel(mask)==numel(ref.t),'PerformanceAlignment:WeldMask','Planned weld mask must match reference knots.');
    plannedMask=false(n,1);
    plannedMask(range)=interp1(ref.t,double(mask(:)),clamped(range),'previous')==1;
    d.execution.plannedWelding=plannedMask;
end
end
