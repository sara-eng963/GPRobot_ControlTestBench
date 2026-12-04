function record=capturePerformanceTrial(logsout,snapshot,meta,destination)
%CAPTUREPERFORMANCETRIAL Snapshot existing logs and numerical reference data only.
arguments
    logsout (1,1) Simulink.SimulationData.Dataset
    snapshot (1,1) struct
    meta (1,1) struct
    destination (1,1) string = ""
end
required={'trialID','source','targetRevision','sourceRevision','plannerMode'};
assert(all(isfield(meta,required)) && all(strlength(string({meta.trialID,meta.source,meta.targetRevision,meta.sourceRevision,meta.plannerMode}))>0), ...
    'PerformanceCapture:Metadata','Provide trial ID, source, revisions and planner mode.');
assert(all(isfield(snapshot,{'trajectoryReference','trajectoryData'})), ...
    'PerformanceCapture:Snapshot','Provide trajectoryReference and trajectoryData from the same plan.');
ref=snapshot.trajectoryReference;
data=snapshot.trajectoryData;
if isfield(ref,'planID') && isfield(data,'planID')
    assert(string(ref.planID)==string(data.planID),'PerformanceCapture:PlanIdentity','The reference and trajectory data identify different plans.');
end
if isfield(ref,'playback')
    playback=ref.playback;
    ref.playback=struct('knots',playback.knots);
end
snapshot.trajectoryReference=ref;
meta.schemaVersion="1.0";
meta.matlabVersion=string(version);
meta.captureTimeUTC=datetime('now','TimeZone','UTC');
if isfield(ref,'planID')
    if isfield(meta,'planID')
        assert(string(meta.planID)==string(ref.planID),'PerformanceCapture:PlanIdentity','Trial and reference plan IDs differ.');
    end
    meta.planID=string(ref.planID);
elseif ~isfield(meta,'planID')
    meta.planID="";
end
if isstruct(data)
    if ~isfield(meta,'initialQ_rad') && isfield(data,'startJoints'), meta.initialQ_rad=data.startJoints; end
    if ~isfield(meta,'sCurveSettings') && isfield(data,'settings'), meta.sCurveSettings=data.settings; end
    if ~isfield(meta,'case') && isfield(data,'path'), meta.case=string(data.path.type); end
end
spec=performanceSignalSpec();
if isfield(meta,'signalMetadata'), overrides=meta.signalMetadata; else, overrides=struct(); end
record=struct('trial',meta,'reference',snapshot,'signals',struct(),'execution',struct());
found=string(logsout.getElementNames());
rows=spec(:,{'Name','Unit','Kind'});
rows.Status=repmat("unavailable",height(spec),1);
rows.Reason=repmat("No matching Dataset element",height(spec),1);
for k=1:height(spec)
    name=spec.Name(k); width=spec.Width(k); sourceName=name;
    information=struct();
    if isfield(overrides,name)
        information=overrides.(name);
        if isfield(information,'datasetName'), sourceName=string(information.datasetName); end
    end
    indices=find(found==sourceName);
    if numel(indices)~=1
        if numel(indices)>1, rows.Reason(k)="Ambiguous Dataset element name"; end
        continue
    end
    element=getElement(logsout,indices);
    if isa(element,'Simulink.SimulationData.Signal')
        path=element.BlockPath;
        information.datasetBlockPath=strings(0,1);
        for j=1:path.getLength(), information.datasetBlockPath(end+1,1)=string(path.getBlock(j)); end
        information.portIndex=element.PortIndex;
        ts=element.Values;
    else
        ts=element;
    end
    if ~isa(ts,'timeseries')
        rows.Reason(k)="Expected timeseries-valued Dataset element";
        continue
    end
    t=double(ts.Time(:));
    if ~isnumeric(ts.Data) && ~islogical(ts.Data)
        rows.Reason(k)="Expected a real numeric or logical signal";
        continue
    end
    if isempty(t) || any(~isfinite(t)) || ~isreal(ts.Data)
        rows.Reason(k)="Empty/nonfinite time series or complex data";
        continue
    end
    if any(diff(t)<0)
        rows.Reason(k)="Simulation time reversal requires separate native episodes";
        continue
    end
    if ~isempty(ts.TimeInfo.Units) && ~ismember(lower(string(ts.TimeInfo.Units)),["seconds","second","s"])
        rows.Reason(k)="Timestamp units must be simulation seconds";
        continue
    end
    nativeUnits=string(ts.DataInfo.Units);
    if strlength(nativeUnits)>0 && normalizeUnits(nativeUnits)~=normalizeUnits(spec.Unit(k))
        rows.Reason(k)="Dataset units disagree with the canonical SI unit";
        continue
    end
    values=zeros(numel(t),width);
    try
        for i=1:numel(t)
            x=squeeze(getdatasamples(ts,i));
            assert(numel(x)==width && (spec.Kind(k)~="rotation" || isequal(size(x),[3 3])), ...
                'PerformanceCapture:Shape','Dataset sample has incompatible width or rotation shape.');
            values(i,:)=double(x(:)).';
        end
    catch failure
        if ~strcmp(failure.identifier,'PerformanceCapture:Shape'), rethrow(failure); end
        rows.Reason(k)=string(failure.message);
        continue
    end
    if spec.Kind(k)=="rotation", values=reshape(values.',3,3,[]); end
    information.datasetName=sourceName;
    information.nativeUnit=nativeUnits;
    information.nativeShape=size(ts.Data);
    gap=diff(unique(t));
    if isempty(gap), information.observedMedianStep_s=NaN;
    else, information.observedMedianStep_s=median(gap);
    end
    rows.Status(k)="captured"; rows.Reason(k)="";
    record.signals.(name)=struct('t_s',t,'values',values,'unit',spec.Unit(k),'kind',spec.Kind(k),'provenance',information);
end
record.availability=rows;
fields=["runID","repetition","planID","case","commandPeriod_s","planningPeriod_s","sCurveSettings", ...
    "robot","tool","assetRevision","jointOrder","initialQ_rad","modelRevision","sourceModel", ...
    "solverSettings","loggingSettings","testCondition","actuatorProvenance"];
if ~isempty(fieldnames(record.signals))
    c=struct2cell(record.signals);
    starts=cellfun(@(s)s.t_s(1),c);
    stops=cellfun(@(s)s.t_s(end),c);
    record.trial.nativeObservationSpan_s=[min(starts) max(stops)];
end
have=arrayfun(@(field) isfield(record.trial,field) && ~isempty(record.trial.(field)) && ...
    ~(isstring(record.trial.(field)) && all(strlength(record.trial.(field))==0)),fields);
record.trial.omittedMetadata=fields(~have);
if destination~=""
    assert(~isfile(destination),'PerformanceCapture:Overwrite','Choose a new trial MAT file.');
    save(destination,'record');
end
end

function u=normalizeUnits(u)
u=lower(strtrim(string(u)));
u=replace(u,["n*m","n.m","n-m"],"nm");
end
