function [ok,qStart] = plan_taught_trajectory(type,n,Q,P,R)
% Dispatch recorded waypoints through the selected MATLAB planner.

ok = false;
qStart = zeros(6,1);

try
    hold = zeros(6,1);
    if evalin('base','exist(''initialQ'',''var'')')
        initial = evalin('base','initialQ');
        if isnumeric(initial) && isreal(initial) && numel(initial)==6 && all(isfinite(initial),'all')
            hold = initial(:);
        end
    end
    inactive = struct('t',[0;.002],'q',[hold hold], ...
        'qd',zeros(6,2),'qdd',zeros(6,2),'edges',[0 .002], ...
        'validationStatus',"REJECTED");
    publishTrajectoryReference(inactive,[]);
    assignin('base','trajectoryPlannerError',"");
    robot = evalin('base','robot');
    options = evalin('base','trajectoryPlanner');
    if isnumeric(Q) && isreal(Q) && size(Q,1)==6 && ~isempty(Q) && all(isfinite(Q(:,1)))
        joints = robot.Bodies(cellfun(@(b) strcmp(b.Joint.Type,'revolute'),robot.Bodies));
        limits = cell2mat(cellfun(@(b) b.Joint.PositionLimits,joints,'UniformOutput',false).');
        if all(Q(:,1)>=limits(:,1) & Q(:,1)<=limits(:,2))
            inactive.q = [Q(:,1),Q(:,1)];
        end
    end

    if options.mode=="optimized"
        [ref,data] = stage02OptimizedReference(type,n,Q,P,R,robot,options);
    elseif options.mode=="legacy"
        [ref,data] = legacyReference(type,n,Q,P,R,robot);
    else
        error('TrajectoryPlanner:InvalidMode','Select legacy or optimized mode.');
    end
    publishTrajectoryReference(ref,data);
    qStart = ref.q(:,1);
    ok = true;
    fprintf('POSITION PLAN READY: %d samples, %.3f s\n',numel(ref.t),ref.t(end));
catch ME
    assignin('base','trajectoryPlannerError',string(ME.identifier)+" "+string(ME.message));
    if exist('inactive','var'), publishTrajectoryReference(inactive,[]); end
    fprintf(2,'PLANNING FAILED: %s\n',ME.message);
end
end

function [ref,data] = legacyReference(type,n,Q,P,R,robot)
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

end
