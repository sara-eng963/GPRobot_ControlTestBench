function ref = plan_position_approach(qStart,qGoal,T,Ts)
% Interface to the established joint-space trajectory generator.

root = fileparts(fileparts(mfilename('fullpath')));
alg = fullfile(root,'EstablishedAlgorithms','Trajectory');

oldPath = path;
cleanup = onCleanup(@() path(oldPath));

addpath(fullfile(alg,'JointSpace'));
addpath(fullfile(alg,'TimeScaling'));

qStart = qStart(:);
qGoal = qGoal(:);

assert(numel(qStart)==6);
assert(numel(qGoal)==6);
assert(all(isfinite([qStart;qGoal])));

[t,q,qd,qdd,qddd,info] = ...
    generateJointTrajectory(qStart,qGoal,T,Ts);

ref.t = t(:);
ref.q = q.';
ref.qd = qd.';
ref.qdd = qdd.';
ref.qddd = qddd.';
ref.edges = [0 t(end)];
ref.info = info;

assert(all(isfinite(ref.q(:))));
assert(max(abs(ref.q(:,1)-qStart))<1e-10);
assert(max(abs(ref.q(:,end)-qGoal))<1e-10);

end
