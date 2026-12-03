function [qRef,duration,ok] = approach_position_sample(startPlan,t,q,qGoal,Ts)
% Playback adapter for the established quintic approach planner.

persistent ref

qRef = q(:);
duration = 0;
ok = false;

if startPlan
    ref = [];

    try
        q0 = q(:);
        q1 = qGoal(:);

        % Simulation commissioning limits.
        vMax = 0.15*ones(6,1);
        aMax = 0.30*ones(6,1);

        dq = abs(q1-q0);

        Tv = max(1.875*dq./vMax);
        Ta = max(sqrt((10/sqrt(3))*dq./aMax));

        T = max([Ts,Tv,Ta]);
        T = ceil(T/Ts)*Ts;

        ref = plan_position_approach(q0,q1,T,Ts);

        fprintf('Approach planned: %.3f s\n',T);

    catch ME
        ref = [];
        fprintf(2,'Approach planning failed: %s\n',ME.message);
    end
end

if isempty(ref)
    return;
end

duration = ref.t(end);
t = min(max(t,0),duration);

qRef = interp1(ref.t,ref.q.',t,'linear').';
ok = all(isfinite(qRef));

end
