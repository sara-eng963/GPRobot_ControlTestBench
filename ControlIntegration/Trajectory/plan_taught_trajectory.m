function [ok,qStart] = plan_taught_trajectory(type,n,Q,P,R)
% Dispatch recorded waypoints to established position planners.

ok = false;
qStart = zeros(6,1);

try
    robot = evalin('base','robot');

    assert(isscalar(n) && n==floor(n));
    assert(n>=2 && n<=100);

    switch type

        case 1
            assert(n==2,'Line requires two waypoints.');
            planner = @plan_position_line;

        case 2
            assert(n==3,'Arc requires three waypoints.');
            planner = @plan_position_arc;

        case 3
            assert(n==3,'Full circle requires three waypoints.');
            planner = @plan_position_fullcircle;

        case 4
            assert(n>=3,'Multi-segment requires at least three waypoints.');
            planner = @plan_position_multisegment;

        otherwise
            error('Invalid trajectory type.');

    end

    data = planner(robot,Q(:,1),P(:,1:n),R(:,:,1:n));

    %% Common position reference format

    ref.t = data.tGlobal(:);
    ref.q = data.qPath;
    ref.qd = data.qDot;
    ref.qdd = data.qDDot;

    %% Validate planner output

    N = numel(ref.t);

    assert(N>=2);
    assert(isequal(size(ref.q),[6 N]));
    assert(isequal(size(ref.qd),[6 N]));
    assert(isequal(size(ref.qdd),[6 N]));
    assert(all(isfinite(ref.t)));
    assert(all(diff(ref.t)>0));
    assert(all(isfinite(ref.q(:))));
    assert(all(isfinite(ref.qd(:))));
    assert(all(isfinite(ref.qdd(:))));
    assert(all(data.ikConverged));

    %% Preserve original segment boundaries

    boundaries = find(diff(data.segmentIndexPath)~=0);
    boundaries = boundaries(:);

    ref.edges = [ref.t(1);ref.t(boundaries);ref.t(end)].';

    qStart = ref.q(:,1);

    %% Publish only after successful planning

    assignin('base','trajectoryData',data);
    assignin('base','trajectoryReference',ref);
    assignin('base','trajectoryDuration',ref.t(end));

    ok = true;

    fprintf('POSITION PLAN READY: %d samples, %.3f s\n', ...
        N,ref.t(end));

catch ME
    fprintf(2,'PLANNING FAILED: %s\n',ME.message);
end

end
