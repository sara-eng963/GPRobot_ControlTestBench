function [duration,goal] = trajectory_final_info()
% Return final time and position of the active trajectory.
ref = evalin('base','trajectoryReference');
duration = ref.t(end);
goal = ref.q(:,end);
end
