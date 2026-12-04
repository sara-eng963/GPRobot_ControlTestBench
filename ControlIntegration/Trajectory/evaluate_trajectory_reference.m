function [q,qd,qdd] = evaluate_trajectory_reference(t_ref)
% Evaluate the currently published trajectory, keeping only one active cubic.
persistent planID state previous
ref = evalin('base','trajectoryReference');
if ~isfield(ref,'playback')
    planID = [];
    state = [];
    previous = [];
    t = ref.t(:);
    t_ref = max(t(1),min(t_ref(:),t(end)));
    q = interp1(t,ref.q.',t_ref,'linear').';
    qd = interp1(t,ref.qd.',t_ref,'linear').';
    qdd = interp1(t,ref.qdd.',t_ref,'linear').';
    return
end
assert(isnumeric(t_ref) && isreal(t_ref) && all(isfinite(t_ref),'all'), ...
    'TrajectoryPlayback:InvalidTime','Reference query must be finite and real.');
knots = ref.playback.knots;
if isempty(planID) || planID~=ref.planID
    planID = ref.planID;
    state = [];
    previous = -inf;
end
q = zeros(6,numel(t_ref));
qd = q;
qdd = q;
for k = 1:numel(t_ref)
    x = t_ref(k);
    if x<previous
        state = [];
    end
    previous = x;
    if x>=ref.t(end)
        q(:,k) = ref.q(:,end);
        continue
    elseif x<ref.t(1)
        q(:,k) = ref.q(:,1);
        continue
    end
    tick = single(x);
    if isempty(state) || tick<state.start || tick>=knots.t(state.i+1)
        index = min(discretize(tick,knots.t),numel(knots.t)-1);
        if isempty(state) || state.i~=index
            state = ref.playback.enter(knots,index);
        end
    end
    [position,velocity,acceleration] = ref.playback.evaluate(state,tick);
    if tick==knots.t(state.i)
        position = knots.q(state.i,:);
        velocity = knots.v(state.i,:);
    elseif tick==knots.t(end)
        position = knots.q(end,:);
        velocity = knots.v(end,:);
    end
    q(:,k) = position.';
    qd(:,k) = velocity.';
    qdd(:,k) = acceleration.';
end
end
