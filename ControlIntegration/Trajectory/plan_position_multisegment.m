function data = plan_position_multisegment(rbt,qStart,P,R)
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


assert(size(P,2)>=3);
assert(size(R,3)==size(P,2));
waypoints = P;
numWaypoints = size(P,2);
numSegments = numWaypoints-1;
waypointNames = "P" + string(1:numWaypoints);
RConstant = R(:,:,1);



%% ========================================================================
% 6. PATH + TRAJECTORY SETTINGS
% =========================================================================

% Dense geometric samples are generated first.
numGeometryPointsPerSegment = 100;

% arcLengthParameterize() then resamples the geometric path approximately
% every 5 mm.
arcLengthSpacing = 0.005;      % [m]

% Physical Cartesian motion requirements.
desiredTCPSpeed = 0.10;        % [m/s]
desiredTCPAccel = 0.25;        % [m/s^2]

% Time sampling.
dt = 0.05;                     % [s]


%% ========================================================================
% 7. GLOBAL STORAGE
% =========================================================================

TPath = zeros(4,4,0);
pPath = zeros(3,0);

tGlobal = [];
tcpSpeedPath = [];
arcPositionPath = [];
segmentIndexPath = [];

% Geometry-only storage for visualization.
rawGeometryPath = zeros(3,0);
arcGeometryPath = zeros(3,0);

currentGlobalTime = 0;
currentGlobalArcLength = 0;


%% ========================================================================
% 8. GENERATE + ARC-LENGTH PARAMETERIZE + TIME-SCALE EACH SEGMENT
% =========================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf(' ARC-LENGTH CARTESIAN TRAJECTORY PIPELINE\n');
fprintf('============================================================\n');

for segment = 1:numSegments

    %% --------------------------------------------------------------------
    % Segment endpoints
    % ---------------------------------------------------------------------

    pStartSegment = waypoints(:,segment);
    pEndSegment = waypoints(:,segment+1);


    %% --------------------------------------------------------------------
    % A. Generate raw geometric line
    % ---------------------------------------------------------------------

    rawSegment = generateLineWaypoints( ...
        pStartSegment, ...
        pEndSegment, ...
        numGeometryPointsPerSegment);


    %% --------------------------------------------------------------------
    % B. Arc-length parameterize geometric line
    % ---------------------------------------------------------------------
    %
    % arcSegment     -> Cartesian path samples approximately equally spaced
    %                   in physical distance
    %
    % lOriginal      -> cumulative arc length of rawSegment
    %
    % lArc           -> physical arc-length locations of arcSegment samples

    [arcSegment, lOriginal, lArc] = ...
        arcLengthParameterize(rawSegment,arcLengthSpacing);

    segmentLength = lOriginal(end);

    if segmentLength <= eps
        error('Segment %s -> %s has zero length.', ...
            waypointNames(segment), waypointNames(segment+1));
    end


    %% --------------------------------------------------------------------
    % C. Convert physical TCP limits to normalized path limits
    % ---------------------------------------------------------------------
    %
    % Time scaling still uses normalized:
    %
    %       0 <= s <= 1
    %
    % Because:
    %
    %       l = L*s
    %
    % then:
    %
    %       lDot  = L*sDot
    %       lDDot = L*sDDot
    %
    % For arc-length parameterized Cartesian motion:
    %
    %       TCP speed = lDot
    %
    % therefore:
    %
    %       sDotMax  = desiredTCPSpeed / L
    %       sDDotMax = desiredTCPAccel / L

    sDotMax = desiredTCPSpeed / segmentLength;
    sDDotMax = desiredTCPAccel / segmentLength;


    %% --------------------------------------------------------------------
    % D. Generate normalized time scaling s(t)
    % ---------------------------------------------------------------------

    [ ...
        tSegment, ...
        sSegment, ...
        sDotSegment, ...
        sDDotSegment, ...
        ~, ...
        profileInfo ...
    ] = trapezoidalTimeScaling( ...
            sDotMax, ...
            sDDotMax, ...
            dt);

    tSegment = tSegment(:).';
    sSegment = sSegment(:).';
    sDotSegment = sDotSegment(:).';
    sDDotSegment = sDDotSegment(:).';


    %% --------------------------------------------------------------------
    % E. Convert normalized progress s(t) to physical arc length l(t)
    % ---------------------------------------------------------------------

    lTimed = segmentLength * sSegment;

    % Physical TCP speed along an arc-length-parameterized path.
    tcpSpeedSegment = segmentLength * sDotSegment;


    %% --------------------------------------------------------------------
    % F. Evaluate Cartesian path p(l(t))
    % ---------------------------------------------------------------------
    %
    % arcSegment is known at physical arc-length locations lArc.
    % We now ask: where on that geometric path should the TCP be at every
    % time-scaled physical distance lTimed?

    pSegment = zeros(3,numel(lTimed));

    for axisIndex = 1:3

        pSegment(axisIndex,:) = interp1( ...
            lArc, ...
            arcSegment(axisIndex,:), ...
            lTimed, ...
            'linear');

    end


    %% --------------------------------------------------------------------
    % G. Build Cartesian pose trajectory
    % ---------------------------------------------------------------------

    numberOfSegmentSamples = numel(tSegment);

    TSegment = zeros(4,4,numberOfSegmentSamples);

    for k = 1:numberOfSegmentSamples

        T = eye(4);

        T(1:3,1:3) = RConstant;
        T(1:3,4) = pSegment(:,k);

        TSegment(:,:,k) = T;

    end


    %% --------------------------------------------------------------------
    % H. Convert local arc length to cumulative/global arc length
    % ---------------------------------------------------------------------

    lGlobalSegment = currentGlobalArcLength + lTimed;


    %% --------------------------------------------------------------------
    % I. Remove duplicate connection sample
    % ---------------------------------------------------------------------

    if segment > 1

        tSegment = tSegment(2:end);
        pSegment = pSegment(:,2:end);
        TSegment = TSegment(:,:,2:end);

        tcpSpeedSegment = tcpSpeedSegment(2:end);
        lGlobalSegment = lGlobalSegment(2:end);

    end


    %% --------------------------------------------------------------------
    % J. Convert local time to global time
    % ---------------------------------------------------------------------

    tSegmentGlobal = currentGlobalTime + tSegment;


    %% --------------------------------------------------------------------
    % K. Append timed trajectory
    % ---------------------------------------------------------------------

    TPath = cat(3,TPath,TSegment);

    pPath = [
        pPath ...
        pSegment
    ];

    tGlobal = [
        tGlobal ...
        tSegmentGlobal
    ];

    tcpSpeedPath = [
        tcpSpeedPath ...
        tcpSpeedSegment
    ];

    arcPositionPath = [
        arcPositionPath ...
        lGlobalSegment
    ];

    segmentIndexPath = [
        segmentIndexPath ...
        segment * ones(1,numel(tSegment))
    ];


    %% --------------------------------------------------------------------
    % L. Append geometry for comparison plots
    % ---------------------------------------------------------------------

    if segment > 1
        rawSegmentToAppend = rawSegment(:,2:end);
        arcSegmentToAppend = arcSegment(:,2:end);
    else
        rawSegmentToAppend = rawSegment;
        arcSegmentToAppend = arcSegment;
    end

    rawGeometryPath = [
        rawGeometryPath ...
        rawSegmentToAppend
    ];

    arcGeometryPath = [
        arcGeometryPath ...
        arcSegmentToAppend
    ];


    %% --------------------------------------------------------------------
    % M. Console summary
    % ---------------------------------------------------------------------

    fprintf( ...
        ['Segment %s -> %s | L = %.4f m | Raw = %d pts | ' ...
         'Arc = %d pts | Profile = %-11s | T = %.3f s | ' ...
         'Peak TCP = %.4f m/s\n'], ...
        waypointNames(segment), ...
        waypointNames(segment+1), ...
        segmentLength, ...
        size(rawSegment,2), ...
        size(arcSegment,2), ...
        profileInfo.type, ...
        profileInfo.T, ...
        max(tcpSpeedSegment));


    %% --------------------------------------------------------------------
    % N. Advance global offsets
    % ---------------------------------------------------------------------

    currentGlobalTime = currentGlobalTime + profileInfo.T;
    currentGlobalArcLength = currentGlobalArcLength + segmentLength;

end




numSamples = numel(tGlobal);

qPath = zeros(n,numSamples);

ikConverged = false(1,numSamples);
ikIterations = zeros(1,numSamples);

qSeed = qStart;

fprintf('\n');
fprintf('============================================================\n');
fprintf(' SEQUENTIAL ADLS IK\n');
fprintf('============================================================\n');

for k = 1:numSamples

    [qSolution,info] = ADLS_IK( ...
        robot, ...
        TPath(:,:,k), ...
        qSeed);

    ikConverged(k) = info.converged;
    ikIterations(k) = info.iterations;

    if ~info.converged

        segment = segmentIndexPath(k);

        fprintf('\n');
        fprintf('IK FAILURE\n');
        fprintf('----------\n');
        fprintf('Global sample: %d / %d\n',k,numSamples);
        fprintf( ...
            'Segment: %s -> %s\n', ...
            waypointNames(segment), ...
            waypointNames(segment+1));
        fprintf('Position error: %.3e m\n',info.positionError);
        fprintf('Orientation error: %.3e rad\n',info.orientationError);

        error('Arc-length trajectory failed during sequential ADLS IK.');

    end

    qPath(:,k) = qSolution;
    qSeed = qSolution;

end

fprintf('Successful IK samples: %d / %d\n', ...
    sum(ikConverged),numSamples);

fprintf('============================================================\n');




positionError = zeros(1,numSamples);
orientationError = zeros(1,numSamples);

pAchieved = zeros(3,numSamples);

for k = 1:numSamples

    TAchieved = controlFK( ...
        robot, ...
        qPath(:,k));

    pAchieved(:,k) = TAchieved(1:3,4);

    positionError(k) = norm( ...
        TPath(1:3,4,k) - ...
        TAchieved(1:3,4));

    orientationError(k) = rotationError( ...
        TPath(1:3,1:3,k), ...
        TAchieved(1:3,1:3));

end

fprintf('\n');
fprintf('============================================================\n');
fprintf(' INDEPENDENT FK VALIDATION\n');
fprintf('============================================================\n');
fprintf('Maximum position error:    %.3e m\n',max(positionError));
fprintf('Maximum orientation error: %.3e rad\n',max(orientationError));
fprintf('Maximum IK iterations:     %d\n',max(ikIterations));
fprintf('============================================================\n');




qDot = zeros(size(qPath));
qDDot = zeros(size(qPath));

for joint = 1:n

    qDot(joint,:) = gradient( ...
        qPath(joint,:), ...
        tGlobal);

    qDDot(joint,:) = gradient( ...
        qDot(joint,:), ...
        tGlobal);

end


%% ========================================================================
% 16. JOINT LIMIT CHECKS
% =========================================================================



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


function angle = rotationError(RTarget,RActual)

RRelative = RTarget * RActual';

c = (trace(RRelative)-1)/2;
c = max(-1,min(1,c));

angle = acos(c);

end


%% ========================================================================
% LOCAL FUNCTION — PASS / FAIL
% =========================================================================
