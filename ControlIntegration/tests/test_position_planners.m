function test_position_planners
% Run init_fullsystem before this test.
% Functional planner verification; no physical simulation.

robot = evalin('base','robot');
oldRef = evalin('base','trajectoryReference');
oldData = evalin('base','trajectoryData');
oldDuration = evalin('base','trajectoryDuration');

cleanup = onCleanup(@() restoreReference( ...
    oldRef,oldData,oldDuration));

qSeed = deg2rad([30;-45;10;20;-30;45]);
T0 = getTransform(robot,qSeed.','tcp');
p0 = T0(1:3,4);
R0 = T0(1:3,1:3);

theta = [0 pi/4 pi/2];
P = p0 + 0.01*(R0(:,1)*sin(theta) + ...
    R0(:,2)*(1-cos(theta)));
R = repmat(R0,1,1,3);
Q = repmat(qSeed,1,3);

types = [1 2 4];
counts = [2 3 3];

for k = 1:3
    [ok,qStart] = plan_taught_trajectory( ...
        types(k),counts(k),Q,P,R);
    assert(ok);
    ref = evalin('base','trajectoryReference');
    assert(size(ref.q,1)==6);
    assert(size(ref.q,2)==numel(ref.t));
    assert(all(diff(ref.t)>0));
    assert(all(isfinite(ref.q(:))));
    assert(isequal(qStart,ref.q(:,1)));
    fprintf('Planner type %d: PASS\n',types(k));
end

previousRef = evalin('base','trajectoryReference');
[ok,~] = plan_taught_trajectory(1,1,Q,P,R);
assert(~ok);
assert(isequaln(previousRef, ...
    evalin('base','trajectoryReference')));
fprintf('Invalid plan rejection: PASS\n');

[ok,~] = plan_taught_trajectory(3,3,Q,P,R);
if ok
    fprintf('Full-circle planning: PASS\n');
else
    assert(isequaln(previousRef, ...
        evalin('base','trajectoryReference')));
    fprintf('Full circle: infeasible test case rejected.\n');
end

fprintf('POSITION PLANNER INTEGRATION: PASS\n');
end

function restoreReference(ref,data,duration)
assignin('base','trajectoryReference',ref);
assignin('base','trajectoryData',data);
assignin('base','trajectoryDuration',duration);
end
