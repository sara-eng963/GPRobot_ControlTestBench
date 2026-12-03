function data = plan_position_fullcircle(rbt,qStart,P,R)
% Integration of the original main-branch line pipeline.
% Source commit: bc7c417.

assert(strcmp(rbt.DataFormat,'row'));
assert(size(P,1)==3);
assert(size(R,1)==3 && size(R,2)==3);

qStart = qStart(:);
assert(numel(qStart)==6);

root = fileparts(fileparts(mfilename('fullpath')));
alg = fullfile(root,'EstablishedAlgorithms','Trajectory');
oldPath = path;
cleanup = onCleanup(@() path(oldPath));

addpath(fullfile(alg,'Geometry'));
addpath(fullfile(alg,'TimeScaling'));
addpath(fullfile(alg,'IK'));

robot.model = rbt;
robot.dof = 6;

limits = zeros(0,2);
for i = 1:numel(rbt.Bodies)
    joint = rbt.Bodies{i}.Joint;
    if ~strcmp(joint.Type,'fixed')
        assert(strcmp(joint.Type,'revolute'));
        limits(end+1,:) = joint.PositionLimits;
    end
end

assert(isequal(size(limits),[6 2]));
robot.limits.qMin = limits(:,1);
robot.limits.qMax = limits(:,2);

assert(all(qStart >= limits(:,1) & qStart <= limits(:,2)));

n = robot.dof;


assert(size(P,2)==3);
assert(size(R,3)==3);
P1 = P(:,1);
P2 = P(:,2);
P3 = P(:,3);
direction = +1;
RConstant = R(:,:,1);

numGeometryPointsPerSegment = 400;   % dense samples for a closed loop

[rawSegment, arcInfo] = generateFullCircleWaypoints( ...
    P1, P2, P3, direction, numGeometryPointsPerSegment);

% Start orientation: must equal RConstant so the first IK sample matches qStart.

R_start = RConstant;
R_end = R_start;
q_start_orientation = rotm2quat_custom(R_start);
q_end_orientation = rotm2quat_custom(R_end);

%% ========================================================================
% 6. PATH + TRAJECTORY SETTINGS
% =========================================================================
arcLengthSpacing = 0.005;
desiredTCPSpeed  = 0.10;
desiredTCPAccel  = 0.25;
desiredTCPJerk  = 1.00;
dt               = 0.05;



%% ========================================================================
% 7. GLOBAL STORAGE
% =========================================================================
TPath    = zeros(4,4,0);
pPath    = zeros(3,0);
quatPath = zeros(4,0);

tGlobal          = [];
tcpSpeedPath     = [];
arcPositionPath  = [];
segmentIndexPath = [];

rawGeometryPath = zeros(3,0);
arcGeometryPath = zeros(3,0);

currentGlobalTime      = 0;
currentGlobalArcLength = 0;


%% ========================================================================
% 8. ARC-LENGTH PARAMETERIZE + TIME-SCALE
% =========================================================================
fprintf('\n');
fprintf('============================================================\n');
fprintf(' FULL-CIRCLE TRAJECTORY PIPELINE\n');
fprintf('============================================================\n');

segment = 1;

% B. Arc-length parameterization
[arcSegment, lOriginal, lArc] = ...
    arcLengthParameterize(rawSegment, arcLengthSpacing);

% Physical path length
segmentLength = lOriginal(end);

if segmentLength <= eps
    error('Full circle has zero length.');
end

% C. Normalized limits
%
% The S-curve time scaling operates on the normalized path coordinate:
%
%       0 <= s <= 1
%
% Therefore:
%
%   sDotMax   = vMax / L
%   sDDotMax  = aMax / L
%   sDDDotMax = jMax / L
%
% where L is the physical circumference.

sDotMax   = desiredTCPSpeed / segmentLength;
sDDotMax  = desiredTCPAccel / segmentLength;
sDDDotMax = desiredTCPJerk / segmentLength;

% D. S-curve time scaling
[tSegment, sSegment, sDotSegment, sDDotSegment, sDDDotSegment, profileInfo] = ...
    sCurveTimeScaling(sDotMax, sDDotMax, sDDDotMax, dt);

tSegment      = tSegment(:).';
sSegment      = sSegment(:).';
sDotSegment   = sDotSegment(:).';
sDDotSegment  = sDDotSegment(:).';
sDDDotSegment = sDDDotSegment(:).';

% D.5. Orientation along the loop
quatSegment = zeros(4,numel(sSegment));

for k = 1:numel(sSegment)
    quatSegment(:,k) = orientationFromArc( ...
        q_start_orientation, q_end_orientation, ...
        arcInfo.axis, arcInfo.thetaTotal, sSegment(k));
end

% E. Physical arc length
lTimed          = segmentLength * sSegment;
tcpSpeedSegment = segmentLength * sDotSegment;

% F. Cartesian position
pSegment = zeros(3,numel(lTimed));

for axisIndex = 1:3
    pSegment(axisIndex,:) = interp1( ...
        lArc, arcSegment(axisIndex,:), lTimed, 'linear');
end

% G. Cartesian pose
numberOfSegmentSamples = numel(tSegment);

TSegment = zeros(4,4,numberOfSegmentSamples);

for k = 1:numberOfSegmentSamples
    T = eye(4);

    T(1:3,1:3) = quat2rotm_custom(quatSegment(:,k));
    T(1:3,4)   = pSegment(:,k);

    TSegment(:,:,k) = T;
end

% H-K. Global accumulation
lGlobalSegment = currentGlobalArcLength + lTimed;
tSegmentGlobal = currentGlobalTime + tSegment;

TPath    = cat(3,TPath,TSegment);
pPath    = [pPath    pSegment];
quatPath = [quatPath quatSegment];

tGlobal          = [tGlobal tSegmentGlobal];
tcpSpeedPath     = [tcpSpeedPath tcpSpeedSegment];
arcPositionPath  = [arcPositionPath lGlobalSegment];
segmentIndexPath = [segmentIndexPath segment*ones(1,numel(tSegment))];

rawGeometryPath = rawSegment;
arcGeometryPath = arcSegment;

fprintf(['Full circle | L = %.4f m | Raw = %d pts | Arc = %d pts | ' ...
         'Profile = %-11s | T = %.3f s | Peak TCP = %.4f m/s\n'], ...
    segmentLength, size(rawSegment,2), size(arcSegment,2), ...
    profileInfo.type, profileInfo.T, max(tcpSpeedSegment));

currentGlobalTime      = currentGlobalTime + profileInfo.T;
currentGlobalArcLength = currentGlobalArcLength + segmentLength;


numSamples = numel(tGlobal);

qPath        = zeros(n,numSamples);
ikConverged  = false(1,numSamples);
ikIterations = zeros(1,numSamples);
qSeed = qStart;

fprintf('\n============================================================\n');
fprintf(' SEQUENTIAL ADLS IK\n');
fprintf('============================================================\n');

for k = 1:numSamples
    [qSolution,info] = ADLS_IK(robot, TPath(:,:,k), qSeed);
    ikConverged(k)  = info.converged;
    ikIterations(k) = info.iterations;

    if ~info.converged
        fprintf('\nIK FAILURE at sample %d / %d\n',k,numSamples);
        fprintf('Position error:    %.3e m\n',info.positionError);
        fprintf('Orientation error: %.3e rad\n',info.orientationError);
        error('Full-circle trajectory failed during sequential ADLS IK.');
    end

    qPath(:,k) = qSolution;
    qSeed      = qSolution;
end

fprintf('Successful IK samples: %d / %d\n',sum(ikConverged),numSamples);
fprintf('============================================================\n');




positionError    = zeros(1,numSamples);
orientationError = zeros(1,numSamples);
pAchieved        = zeros(3,numSamples);

for k = 1:numSamples
    TAchieved = controlFK(robot, qPath(:,k));
    pAchieved(:,k) = TAchieved(1:3,4);
    positionError(k) = norm(TPath(1:3,4,k) - TAchieved(1:3,4));
    orientationError(k) = rotationError( ...
        TPath(1:3,1:3,k), TAchieved(1:3,1:3));
end

fprintf('\n============================================================\n');
fprintf(' INDEPENDENT FK VALIDATION\n');
fprintf('============================================================\n');
fprintf('Maximum position error:    %.3e m\n',max(positionError));
fprintf('Maximum orientation error: %.3e rad\n',max(orientationError));
fprintf('Maximum IK iterations:     %d\n',max(ikIterations));
fprintf('============================================================\n');




qDot  = zeros(size(qPath));
qDDot = zeros(size(qPath));
for joint = 1:n
    qDot(joint,:)  = gradient(qPath(joint,:), tGlobal);
    qDDot(joint,:) = gradient(qDot(joint,:), tGlobal);
end



data.tGlobal = tGlobal;
data.qPath = qPath;
data.qDot = qDot;
data.qDDot = qDDot;
data.pPath = pPath;
data.TPath = TPath;
data.ikConverged = ikConverged;
data.positionError = positionError;
data.orientationError = orientationError;
data.segmentIndexPath = segmentIndexPath;
data.profileInfo = profileInfo;
end

function T = controlFK(robot,q)
T = getTransform(robot.model,q(:).','tcp');
end


function angle = rotationError(RTarget, RActual)
RRelative = RTarget * RActual';
c = (trace(RRelative)-1)/2;
c = max(-1,min(1,c));
angle = acos(c);
end


function q = orientationFromArc(q_start, q_end, axis, thetaTotal, s)
axis = axis(:) / norm(axis);
q_start = quatNormalize_custom(q_start);
q_end   = quatNormalize_custom(q_end);

halfS    = 0.5 * s * thetaTotal;
q_path_s = quatNormalize_custom([cos(halfS); sin(halfS)*axis]);
q_pred_s = quatMultiply_custom(q_path_s, q_start);

halfFull   = 0.5 * thetaTotal;
q_path_f   = quatNormalize_custom([cos(halfFull); sin(halfFull)*axis]);
q_pred_end = quatMultiply_custom(q_path_f, q_start);

q_pred_end_inv = quatConjugate_custom(q_pred_end);
q_leftover = quatNormalize_custom( ...
    quatMultiply_custom(q_end, q_pred_end_inv));
if q_leftover(1) < 0
    q_leftover = -q_leftover;
end

q_identity   = [1;0;0;0];
q_leftover_s = quatSlerp_custom(q_identity, q_leftover, s);

q = quatNormalize_custom( quatMultiply_custom(q_leftover_s, q_pred_s) );
end


function q = quatMultiply_custom(a, b)
wa=a(1); xa=a(2); ya=a(3); za=a(4);
wb=b(1); xb=b(2); yb=b(3); zb=b(4);
q = [ wa*wb - xa*xb - ya*yb - za*zb;
      wa*xb + xa*wb + ya*zb - za*yb;
      wa*yb - xa*zb + ya*wb + za*xb;
      wa*zb + xa*yb - ya*xb + za*wb ];
end


function qc = quatConjugate_custom(q)
qc = [q(1); -q(2); -q(3); -q(4)];
end


function q = rotm2quat_custom(R)
tr = R(1,1) + R(2,2) + R(3,3);
if tr > 0
    S = sqrt(tr + 1.0) * 2;
    w = 0.25*S; x = (R(3,2)-R(2,3))/S;
    y = (R(1,3)-R(3,1))/S; z = (R(2,1)-R(1,2))/S;
elseif (R(1,1) > R(2,2)) && (R(1,1) > R(3,3))
    S = sqrt(1.0 + R(1,1) - R(2,2) - R(3,3)) * 2;
    w = (R(3,2)-R(2,3))/S; x = 0.25*S;
    y = (R(1,2)+R(2,1))/S; z = (R(1,3)+R(3,1))/S;
elseif R(2,2) > R(3,3)
    S = sqrt(1.0 + R(2,2) - R(1,1) - R(3,3)) * 2;
    w = (R(1,3)-R(3,1))/S; x = (R(1,2)+R(2,1))/S;
    y = 0.25*S; z = (R(2,3)+R(3,2))/S;
else
    S = sqrt(1.0 + R(3,3) - R(1,1) - R(2,2)) * 2;
    w = (R(2,1)-R(1,2))/S; x = (R(1,3)+R(3,1))/S;
    y = (R(2,3)+R(3,2))/S; z = 0.25*S;
end
q = quatNormalize_custom([w;x;y;z]);
end


function R = quat2rotm_custom(q)
q = quatNormalize_custom(q);
w=q(1); x=q(2); y=q(3); z=q(4);
R = [1-2*(y^2+z^2),  2*(x*y - z*w),  2*(x*z + y*w);
     2*(x*y + z*w),  1-2*(x^2+z^2),  2*(y*z - x*w);
     2*(x*z - y*w),  2*(y*z + x*w),  1-2*(x^2+y^2)];
end


function qn = quatNormalize_custom(q)
nrm = sqrt(q(1)^2 + q(2)^2 + q(3)^2 + q(4)^2);
if nrm < eps
    qn = [1;0;0;0];
else
    qn = q / nrm;
end
end


function qs = quatSlerp_custom(q0, q1, s)
q0 = quatNormalize_custom(q0);
q1 = quatNormalize_custom(q1);
d = q0(1)*q1(1) + q0(2)*q1(2) + q0(3)*q1(3) + q0(4)*q1(4);
if d < 0, q1 = -q1; d = -d; end
d = max(-1, min(1, d));
if d > 0.9995
    qs = quatNormalize_custom(q0 + s*(q1 - q0));
    return;
end
th0 = acos(d);
th  = th0 * s;
q2  = quatNormalize_custom(q1 - q0*d);
qs  = q0*cos(th) + q2*sin(th);
end
