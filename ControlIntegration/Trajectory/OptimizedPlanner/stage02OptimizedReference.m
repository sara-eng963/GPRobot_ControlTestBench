function [ref,plan] = stage02OptimizedReference(type,n,Q,P,R,robot,options)
%STAGE02OPTIMIZEDREFERENCE Build a validated reference without publishing it.
request = stage01TaughtRequest(type,n,Q,P,R,robot,"enforce_recorded_waypoints", ...
    options.PlanningPeriod,options.CommandPeriod);
dependencies = openStage01Dependencies(options.sourceRoot);
taught = rmfield(request,{'simulinkType','kind','waypointCount','recordedJoints_rad', ...
    'planningPeriod_s','commandPeriod_s'});
[plan,sourceRobot] = planPositionBaseline(request.kind,options,taught);
[plan,knots] = prepareOptimizedPlayback(plan,sourceRobot,options.CommandPeriod);
plan.recordedRequest = request;
plan.planID = string(char(java.util.UUID.randomUUID()));
ref = stage01TrajectoryReference(plan);
ref.playback = struct('knots',knots,'enter',@candidateActiveInterval, ...
    'evaluate',@candidateActivePolynomial);
ref.validation = plan.validation;

% Preserve the established trajectoryData fields used by tracking analysis.
plan.tGlobal = plan.t.';
plan.qPath = ref.q;
plan.qDot = ref.qd;
plan.qDDot = ref.qdd;
plan.pPath = plan.pDesired.';
plan.TPath = plan.poseDesired;
plan.ikConverged = plan.ikAccepted.';
plan.positionError = plan.validation.positionResidual_m.';
plan.orientationError = plan.validation.orientationResidual_rad.';
plan.segmentIndexPath = plan.segmentIndex.';
plan.profileInfo = plan.profiles(end).info;
end
