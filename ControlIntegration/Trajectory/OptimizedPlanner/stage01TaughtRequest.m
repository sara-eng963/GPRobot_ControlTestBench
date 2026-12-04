function request = stage01TaughtRequest(type,n,Q,P,R,robot,policy,planningPeriod_s,commandPeriod_s)
%STAGE01TAUGHTREQUEST Convert recorded Simulink buffers without planning.
arguments
    type (1,1) double {mustBeInteger}
    n (1,1) double {mustBeInteger,mustBeInRange(n,2,100)}
    Q double {mustBeReal}
    P double {mustBeReal}
    R double {mustBeReal}
    robot (1,1) rigidBodyTree
    policy (1,1) string {mustBeMember(policy,"enforce_recorded_waypoints")}
    planningPeriod_s (1,1) double {mustBePositive,mustBeFinite}
    commandPeriod_s (1,1) double {mustBePositive,mustBeFinite}
end
kinds = ["line","arc","circle","multi"];
assert(ismember(type,1:4),'Stage01:PathType','Expected Simulink path type 1 through 4.');
countValid = [n==2,n==3,n==3,n>=3];
assert(countValid(type),'Stage01:WaypointCount','Wrong waypoint count for the path type.');
assert(ismatrix(Q) && size(Q,1)==6 && size(Q,2)>=n && ...
    ismatrix(P) && size(P,1)==3 && size(P,2)>=n && ...
    ndims(R)<=3 && size(R,1)==3 && size(R,2)==3 && size(R,3)>=n, ...
    'Stage01:InputShape','Expected Q(6,M), P(3,M), R(3,3,M) with at least n recorded entries.');
assert(commandPeriod_s<=planningPeriod_s,'Stage01:Periods','Command period must not exceed the planning period.');
q = Q(:,1:n).';
p = P(:,1:n).';
r = R(:,:,1:n);
assert(all(isfinite(q),'all') && all(isfinite(p),'all'), ...
    'Stage01:NonfiniteInput','Recorded positions and joints must be finite SI values.');
validateStage01Rotations(r,'Stage01:InvalidRotation');
moving = robot.Bodies(cellfun(@(b) strcmp(b.Joint.Type,'revolute'),robot.Bodies));
assert(strcmp(robot.DataFormat,'row') && numel(moving)==6 && numel(homeConfiguration(robot))==6, ...
    'Stage01:RobotShape','Expected the verified row-format six-revolute-joint model.');
limits = cell2mat(cellfun(@(b) b.Joint.PositionLimits,moving,'UniformOutput',false).');
assert(all(q>=limits(:,1).' & q<=limits(:,2).','all'), ...
    'Stage01:ProvisionalPositionLimit','Recorded joint values exceed configured provisional limits.');
pose = getTransform(robot,q(1,:),'tcp');
assert(norm(pose(1:3,4)-p(1,:).')<=1e-9 && norm(pose(1:3,1:3)-r(:,:,1),'fro')<=1e-8, ...
    'Stage01:InitialPoseMismatch','Recorded initial TCP position and rotation must agree with seed FK.');
request = struct('simulinkType',type,'kind',kinds(type),'waypointCount',n, ...
    'recordedJoints_rad',q,'points_m',p,'rotations_base_tcp',r,'startJoints_rad',q(1,:), ...
    'orientationPolicy',policy,'planningPeriod_s',planningPeriod_s,'commandPeriod_s',commandPeriod_s);
if type==3, request.direction = +1; end  % Existing target full-circle convention.
end
