function runStage01Verification(sourceRoot,evidence)
%RUNSTAGE01VERIFICATION Run read-only robot and synthetic handover tests.
assert(strcmp(version('-release'),'2025b'),'Run Stage 1 with MATLAB R2025b.');
robotChecks = verifyStage01Robot(sourceRoot,evidence);
assert(all(robotChecks.Passed),'Robot compatibility failed. Review the residuals before continuing.');
dependencyPath = openStage01Dependencies(sourceRoot);
here = fileparts(mfilename('fullpath'));
target = fileparts(fileparts(fileparts(here)));
robot = importrobot(fullfile(target,'mechanics','URDF_Assembly_Robot_ver2','urdf', ...
    'URDF_Assembly_Robot_ver2.urdf'),'DataFormat','row');
cfg = testbench_config();

% Synthetic recording with distinct orientations and padded buffers.
Q = repmat(cfg.home_rad.',1,4)+deg2rad([0 4 7 12;0 2 5 3;0 3 8 11;0 0 4 9;0 1 2 4;0 -3 -2 -1]);
P = zeros(3,4);
R = zeros(3,3,4);
for k = 1:4
    T = getTransform(robot,Q(:,k).','tcp');
    P(:,k) = T(1:3,4);
    R(:,:,k) = T(1:3,1:3);
end
Q(:,end+1) = NaN;
P(:,end+1) = NaN;
R(:,:,end+1) = NaN;
periods = {.05,cfg.sampleTime_s};
make = @(type,n,joints,points,rotations) stage01TaughtRequest(type,n,joints,points,rotations, ...
    robot,"enforce_recorded_waypoints",periods{:});
count = [2 3 3 4];
kinds = ["line","arc","circle","multi"];
blocks = false(4,1);
for type = 1:4
    n = count(type);
    req = make(type,n,Q,P,R);
    blocks(type) = req.simulinkType==type && req.kind==kinds(type) && req.waypointCount==n && ...
        isequal(req.recordedJoints_rad,Q(:,1:n).') && isequal(req.points_m,P(:,1:n).') && ...
        isequal(req.rotations_base_tcp,R(:,:,1:n)) && isequal(req.startJoints_rad,Q(:,1).') && ...
        req.orientationPolicy=="enforce_recorded_waypoints" && ...
        req.planningPeriod_s==.05 && req.commandPeriod_s==cfg.sampleTime_s && ...
        ((type==3)==isfield(req,'direction'));
    if type==3, blocks(type) = blocks(type) && req.direction==1; end
end
badRot = R; badRot(:,1,2) = -badRot(:,1,2);
badPosition = P; badPosition(1,1) = badPosition(1,1)+.001;
badStartRot = R; badStartRot(:,:,1) = R(:,:,2);
badJoint = Q; badJoint(1,2) = 4;
inputRejections = [
    rejects(@() make(3,2,Q,P,R),"Stage01:WaypointCount");
    rejects(@() make(3,3,Q(1:5,:),P,R),"Stage01:InputShape");
    rejects(@() make(3,3,Q,P,badRot),"Stage01:InvalidRotation");
    rejects(@() make(3,3,Q,badPosition,R),"Stage01:InitialPoseMismatch");
    rejects(@() make(3,3,Q,P,badStartRot),"Stage01:InitialPoseMismatch");
    rejects(@() make(3,3,badJoint,P,R),"Stage01:ProvisionalPositionLimit");
    rejects(@() stage01TaughtRequest(1,2,Q,P,R,robot,"enforce_recorded_waypoints",.05,.06),"Stage01:Periods")];

% Use pinned timing and evaluators on a small two-segment synthetic reference.
[tLocal,s,sd,sdd,~,info] = sCurveTimeScaling(2,4,16,.05);
tLocal = tLocal(:);
t = [tLocal;tLocal(end)+tLocal(2:end)];
n = numel(t);
mid = numel(tLocal);
stops = [1;mid;n];
p0 = struct('info',info,'length',.01,'time',tLocal);
p1 = struct('info',info,'length',.01,'time',tLocal(end)+tLocal);
plan.t = t;
plan.q = zeros(n,6);
plan.qd = zeros(n,6);
plan.qdd = zeros(n,6);
plan.q(1:mid,1) = .01*s(:);
plan.q(mid:end,1) = .01;
plan.q(mid:end,2) = .01*s(:);
plan.qd(1:mid,1) = .01*sd(:);
plan.qd(mid:end,2) = .01*sd(:);
plan.qdd(1:mid,1) = .01*sdd(:);
plan.qdd(mid:end,2) = .01*sdd(:);
plan.qd(stops,:) = 0;
plan.stopIndices = stops;
plan.segmentBoundaries_s = t(stops);
plan.profiles = [p0,p1];
plan.waypoints = [0 0 0;.01 0 0;.01 .01 0];
plan.path.type = "polyline";
plan.poseDesired = repmat(eye(4),1,1,n);
[p,rotation,~,speed] = continuousCartesianReference(plan,t);
plan.poseDesired(1:3,4,:) = reshape(p.',3,1,n);
plan.poseDesired(1:3,1:3,:) = rotation;
plan.planID = "synthetic-two-segment";
plan.validationStatus = "UNVALIDATED";
ref = stage01TrajectoryReference(plan);
refPass = isequal(ref.t,t) && isequal(ref.q,plan.q.') && isequal(ref.qd,plan.qd.') && ...
    isequal(ref.qdd,plan.qdd.') && isequal(ref.edges,t(stops).') && isequal(ref.stopIndices,stops) && ...
    isequal(ref.segmentBoundaries_s,t(stops)) && isequal(ref.profiles,plan.profiles) && ...
    isequal(ref.poseDesired,plan.poseDesired) && ref.planID==plan.planID && ref.validationStatus=="UNVALIDATED";
bad = plan;
bad.segmentBoundaries_s(2) = bad.segmentBoundaries_s(2)+.002;
badBoundary = rejects(@() stage01TrajectoryReference(bad),"Stage01:ReferenceStops");
bad = plan; bad.qd(mid,1) = .01;
badStop = rejects(@() stage01TrajectoryReference(bad),"Stage01:ReferenceStops");
bad = plan; bad.profiles(1).info = rmfield(bad.profiles(1).info,'phaseJerk');
badProfile = rejects(@() stage01TrajectoryReference(bad),"Stage01:ReferenceProfiles");
a = [1;0;0]; b = [0;1;0]; c = [-1;0;0];
line = generateLineWaypoints(a,b,13);
[arc,arcInfo] = generateCircleWaypoints(a,b,c,13);
[circle,fullInfo] = generateFullCircleWaypoints(a,b,c,+1,13);
geometry = max(abs(line(:,7)-(a+b)/2))<1e-12 && max(abs(vecnorm(arc-arcInfo.center)-1))<1e-12 && ...
    norm(arc(:,7)-b)<1e-12 && isequal(circle(:,end),a) && abs(fullInfo.thetaTotal-2*pi)<1e-12;
[knot,kernel] = candidateHermiteKnots(plan,plan.qd,stops,'single');
[holdQ,holdV] = evaluateActiveHermite(knot,[t(stops);t(end)+cfg.sampleTime_s]);
envelope = hermiteIntervalBounds(structfun(@double,kernel,'UniformOutput',false));
limits = jsondecode(fileread(fullfile(sourceRoot,'Final_Architecture','motor_models','jointVelocityLimits.json')));
names = reshape(string(limits.jointOrder),1,[]);
qdMax = reshape(limits.upperActuatorOutputVelocity_rpm,1,[])*2*pi/60;
plan.ikAccepted = true(n,1);
velocity = thresholdVelocityMetrics("synthetic",.10,plan,qdMax,names);
smoke = [geometry;max(abs(p(stops,:)-plan.waypoints),[],'all')<1e-12 && ...
    max(abs(speed(stops)))<1e-12; ...
    isequal(holdQ,[single(plan.q(stops,:));single(plan.q(end,:))]) && all(holdV==0,'all'); ...
    all(max(envelope.peakJointSpeed,[],1)<qdMax) && strlength(velocity.ViolatingJoints)==0 && ...
    strcmp(limits.validationStatus,'PROVISIONAL_CATALOGUE_LIMITS_HARDWARE_UNVERIFIED')];

checks = table([kinds.'+" request preserves complete recorded data";"Reject mismatched count"; ...
    "Reject mismatched buffer shape";"Reject reflected intermediate rotation"; ...
    "Reject initial TCP position mismatch";"Reject initial TCP orientation mismatch"; ...
    "Reject recorded joints outside provisional limits";"Reject inconsistent periods"; ...
    "Reference matches existing fields and exact S-curve metadata";"Reject changed boundary"; ...
    "Reject nonzero velocity at stop";"Reject missing phase metadata"; ...
    "Pinned exact geometry";"Pinned timing and continuous Cartesian reference"; ...
    "Pinned Hermite stops and terminal hold";"Pinned provisional velocity screen"], ...
    [blocks;inputRejections;refPass;badBoundary;badStop;badProfile;smoke], ...
    'VariableNames',{'Check','Passed'});
writetable(checks,fullfile(evidence,'handover-checks.csv'));
disp(checks);
assert(all(checks.Passed),'Handover contract checks failed.');
end

function yes = rejects(operation,id)
try
    operation();
    yes = false;
catch failure
    if string(failure.identifier)~=id, rethrow(failure); end
    yes = true;
end
end
