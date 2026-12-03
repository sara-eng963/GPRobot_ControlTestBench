function [q,qd,qdd] = evaluate_trajectory_reference(t_ref)
% Interface to the established sampled position trajectory.

ref = evalin('base','trajectoryReference');
t = ref.t(:);
t_ref = max(t(1),min(t_ref(:),t(end)));

q = interp1(t,ref.q.',t_ref,'linear').';
qd = interp1(t,ref.qd.',t_ref,'linear').';
qdd = interp1(t,ref.qdd.',t_ref,'linear').';
end
