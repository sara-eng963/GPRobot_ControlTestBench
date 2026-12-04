function runStage02Verification(sourceRoot,evidence)
%RUNSTAGE02VERIFICATION Focused MATLAB checks without starting Simulink.
assert(strcmp(version('-release'),'2025b'),'Use MATLAB R2025b.');
here = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(fileparts(here)));
addpath(fullfile(root,'ControlIntegration','Trajectory'),root,'-begin');
if ~isfolder(evidence), mkdir(evidence); end
stage01 = fullfile(root,'outputs','stage01-recheck');
runStage01Verification(sourceRoot,stage01);
copyfile(fullfile(stage01,'robot-checks.csv'),fullfile(evidence,'stage01-robot-recheck.csv'));
copyfile(fullfile(stage01,'handover-checks.csv'),fullfile(evidence,'stage01-handover-recheck.csv'));
sourcePaths = openStage01Dependencies(sourceRoot);
[sharedRobot,~,~] = loadTrajectoryRobot();
urdf = fullfile(root,'mechanics','URDF_Assembly_Robot_ver2','urdf','URDF_Assembly_Robot_ver2.urdf');
robot = importrobot(urdf,'DataFormat','row');
cfg = testbench_config();
options = stage02TrajectorySettings();
options.sourceRoot = string(sourceRoot);
options.mode = "optimized";
assignin('base','robot',robot);
assignin('base','initialQ',cfg.home_rad);
assignin('base','trajectoryPlanner',options);
fixtures = jsondecode(fileread(fullfile(sourceRoot,'evidence','experiment-05','fixtures.json')));
ids = ["line-02";"arc-02";"circle-02";"multi-02"];
rows = table();
checks = table();
previousPlan = "";
for type = 1:4
    [Q,P,R] = recordedFixture(fixtures,ids(type),robot,sharedRobot);
    n = size(P,2);
    saveFixture = table((1:n).',Q.',P.',reshape(R,9,n).', ...
        'VariableNames',{'Waypoint','Joint_rad','Point_m','RotationColumnMajor'});
    writetable(saveFixture,fullfile(evidence,ids(type)+"-recorded.csv"));
    request = stage01TaughtRequest(type,n,Q,P,R,robot,"enforce_recorded_waypoints",.05,.002);
    taught = rmfield(request,{'simulinkType','kind','waypointCount','recordedJoints_rad', ...
        'planningPeriod_s','commandPeriod_s'});
    [standalone,modelRobot] = planPositionBaseline(request.kind,options,taught);
    [standalone,knots] = prepareOptimizedPlayback(standalone,modelRobot,.002);

    [ok,start] = plan_taught_trajectory(type,n,Q,P,R);
    assert(ok,'Stage02:FeasibleFixtureRejected','%s: %s',ids(type),evalin('base','trajectoryPlannerError'));
    data = evalin('base','trajectoryData');
    ref = evalin('base','trajectoryReference');
    delta = max(abs(ref.q.'-standalone.q),[],'all');
    agreement = delta==0 && isequal(ref.t,standalone.t) && isequal(ref.qd.',standalone.qd) && ...
        isequal(ref.qdd.',standalone.qdd) && isequal(ref.poseDesired,standalone.poseDesired);
    checks = [checks;test(ids(type)+" standalone/adapter agreement",agreement); ...
        test(ids(type)+" new ID and compatibility shape",ref.planID~=previousPlan && ...
        isequal(size(start),[6 1]) && isequal(start,ref.q(:,1)) && ...
        isequal(evalin('base','qRef'),ref.q) && ref.validationStatus=="NUMERICAL_PASS"); ...
        test(ids(type)+" all recorded rotations retained", ...
        isequal(data.recordedRequest.rotations_base_tcp,R) && ...
        norm(R(:,:,1)-R(:,:,2),'fro')>1e-3)]; %#ok<AGROW>
    previousPlan = ref.planID;

    [~,anchorFrames] = continuousCartesianReference(data,data.validation.orientationAnchorTimes_s);
    if type==3, expected = cat(3,R,R(:,:,1)); else, expected = R; end
    checks = [checks;test(ids(type)+" recorded orientation matching", ...
        max(abs(anchorFrames-expected),[],'all')<1e-8 && ...
        max(data.validation.playbackAnchorOrientationError_rad)<=1e-4)]; %#ok<AGROW>
    tangentJump = NaN;
    if ismember(type,[2 3])
        tangentJump = orientationTangentError(data.taughtOrientation,type==3);
        checks = [checks;test(ids(type)+" C1 circular orientation anchors",tangentJump<2e-4)]; %#ok<AGROW>
    end

    query = sort(unique([ref.t(1:2);mean(ref.t(1:2));ref.segmentBoundaries_s(1:end-1); ...
        ref.t(end)+.037]));
    [q,v,a] = evaluate_trajectory_reference(query);
    [expectQ,expectV,expectA] = evaluateActiveHermite(knots,query);
    checks = [checks;test(ids(type)+" float32 knots, interior and hold", ...
        isequal(q.',double(expectQ)) && isequal(v.',double(expectV)) && ...
        isequal(a.',double(expectA)))]; %#ok<AGROW>
    if type==4
        [~,edge,goal,last] = trajectory_segment_info(1);
        [during,stopped,~] = evaluate_trajectory_reference(edge);
        [finish,finalGoal] = trajectory_final_info();
        [terminal,zeroV,zeroA] = evaluate_trajectory_reference(finish+.002);
        checks = [checks;test("Exact off-grid stop and preserved segment/final APIs", ...
            abs(edge/.002-round(edge/.002))>1e-8 && edge==ref.t(ref.stopIndices(2)) && ...
            isequal(goal,during) && all(stopped==0) && ~last && ...
            finish==ref.t(end) && isequal(finalGoal,terminal) && all(zeroV==0) && all(zeroA==0)); ...
            test("Scalar result dimensions",isequal(size(terminal),[6 1]) && ...
            isequal(size(zeroV),[6 1]) && isequal(size(zeroA),[6 1]))]; %#ok<AGROW>
    end
    later = ref.t(end)*.8;
    earlier = ref.t(end)*.2;
    [replay1,replayV1,replayA1] = evaluate_trajectory_reference(earlier);
    evaluate_trajectory_reference(later);
    [replay2,replayV2,replayA2] = evaluate_trajectory_reference(earlier);
    [sameTime,sameV,sameA] = evaluate_trajectory_reference(earlier);
    clear evaluate_trajectory_reference
    [reset,resetV,resetA] = evaluate_trajectory_reference(earlier);
    checks = [checks;test(ids(type)+" rewind, repeat and reset", ...
        isequal(replay1,replay2,sameTime,reset) && isequal(replayV1,replayV2,sameV,resetV) && ...
        isequal(replayA1,replayA2,sameA,resetA))]; %#ok<AGROW>
    rows = [rows;table(ids(type),request.kind,numel(ref.t),ref.t(end), ...
        max(data.validation.orientationAnchorResidual_rad),max(data.validation.playbackAnchorOrientationError_rad), ...
        max(data.validation.positionResidual_m),tangentJump,max(data.validation.peakJointVelocity_rad_s./ ...
        data.validation.provisionalVelocityLimit_rad_s),data.validation.collisionSamples, ...
        'VariableNames',{'Fixture','Path','Knots','Duration_s','DesiredOrientationMax_rad', ...
        'PlaybackOrientationMax_rad','FKPositionMax_m','OrientationTangentDifference','PeakProvisionalVelocityUtilization', ...
        'CollisionSamples'})]; %#ok<AGROW>
end

[Q,P,R] = recordedFixture(fixtures,"line-02",robot,sharedRobot);
reflection = R; reflection(:,1,2) = -reflection(:,1,2);
mismatch = P; mismatch(1,1) = mismatch(1,1)+.001;
negative = table();
for which = 1:5
    switch which
        case 1
            label = "Invalid rotation";
            nQ = Q; nP = P; nR = reflection;
            id = "Stage01:InvalidRotation";
        case 2
            label = "Start position mismatch";
            nQ = Q; nP = mismatch; nR = R;
            id = "Stage01:InitialPoseMismatch";
        otherwise
            names = ["invalid-unreachable","invalid-branch-step","line-05"];
            expected = ["TrajectoryOptimized:UnreachablePose","TrajectoryOptimized:IKRejected","TrajectoryOptimized:SampledCollision"];
            label = names(which-2);
            [nQ,nP,nR] = archivedNegative(fixtures,label,robot);
            id = expected(which-2);
    end
    [ok,~] = plan_taught_trajectory(1,2,nQ,nP,nR);
    message = string(evalin('base','trajectoryPlannerError'));
    current = evalin('base','trajectoryReference');
    [before,v,a] = evaluate_trajectory_reference(0);
    [after,lateV,lateA] = evaluate_trajectory_reference(5);
    invalidated = ~ok && startsWith(message,id) && current.validationStatus=="REJECTED" && ...
        ~isfield(current,'playback') && isempty(evalin('base','trajectoryData')) && ...
        isequal(before,after) && all([v a lateV lateA]==0,'all');
    negative = [negative;table(label,id,message,invalidated, ...
        'VariableNames',{'Fixture','Expected','Observed','OldPlanInvalidated'})]; %#ok<AGROW>
end
[ok,~] = plan_taught_trajectory(1,2,Q,P,R);
replacement = evalin('base','trajectoryReference');
checks = [checks;test("Success after failed requests replaces the inactive hold", ...
    ok && replacement.validationStatus=="NUMERICAL_PASS" && replacement.planID~=previousPlan)];
options.mode = "legacy";
assignin('base','trajectoryPlanner',options);
[ok,legacyStart] = plan_taught_trajectory(1,2,Q,P,R);
legacy = evalin('base','trajectoryReference');
checks = [checks;test("Legacy dispatch and legacy linear evaluator",ok && ~isfield(legacy,'playback') && ...
    isequal(legacyStart,legacy.q(:,1)) && isequal(evaluate_trajectory_reference(0),legacyStart))];
writetable(rows,fullfile(evidence,'feasible-trajectories.csv'));
writetable(negative,fullfile(evidence,'rejection-cases.csv'));
writetable(checks,fullfile(evidence,'integration-checks.csv'));
disp(rows); disp(negative(:,{'Fixture','OldPlanInvalidated'})); disp(checks);
assert(all(checks.Passed) && all(negative.OldPlanInvalidated),'Stage02:Verification','A Stage 2 check failed.');
clear sourcePaths
verifyStage02Startup(sourceRoot,evidence);
end

function [Q,P,R] = recordedFixture(fixtures,id,robot,shared)
entry = fixtures(strcmp({fixtures.id},id));
P = entry.request.points_m.';
if id=="circle-02"
    circle = generateFullCircleWaypoints(P(:,1),P(:,2),P(:,3),+1,4);
    P = circle(:,1:3);
end
seed = entry.request.startJoints_rad(:).';
T0 = getTransform(robot,seed,'tcp');
origin = T0(1:3,1:3);
n = size(P,2);
Q = zeros(6,n);
R = zeros(3,3,n);
Q(:,1) = seed.';
P(:,1) = T0(1:3,4);
R(:,:,1) = origin;
for k = 2:n
    desired = origin*axang2rotm([0 0 1 .025*(k-1)]);
    solutions = shared.solveIK([desired,P(:,k);0 0 0 1],struct('qSeed',seed));
    assert(solutions.valid,'Stage02:Fixture','An intended recorded pose lacks an analytical branch.');
    seed = solutions.q(1,:);
    recorded = getTransform(robot,seed,'tcp');
    Q(:,k) = seed.';
    P(:,k) = recorded(1:3,4);
    R(:,:,k) = recorded(1:3,1:3);
end
end

function [Q,P,R] = archivedNegative(fixtures,id,robot)
fixture = fixtures(strcmp({fixtures.id},id));
P = fixture.request.points_m.';
seed = fixture.request.startJoints_rad(:);
Q = repmat(seed,1,2);
pose = getTransform(robot,seed.','tcp');
start = pose(1:3,1:3);
R = cat(3,start,start);
if ismember(id,["line-05","invalid-branch-step"])
    R(:,:,2) = start*eul2rotm(deg2rad([15 15 15]),'ZYX');
end
end

function mismatch = orientationTangentError(model,closed)
h = 1e-6;
mismatch = 0;
for x = model.anchors(2:end-1)
    orientations = evaluateTaughtOrientation(model,[x-h,x,x+h],[]);
    mismatch = max(mismatch,norm(orientations(:,:,3)+orientations(:,:,1)-2*orientations(:,:,2),'fro')/h);
end
if closed
    r = evaluateTaughtOrientation(model,[0,h,1-h,1],[]);
    mismatch = max(mismatch,norm((r(:,:,2)-r(:,:,1))-(r(:,:,4)-r(:,:,3)),'fro')/h);
end
end

function row = test(name,passed)
row = table(name,passed,'VariableNames',{'Check','Passed'});
end
