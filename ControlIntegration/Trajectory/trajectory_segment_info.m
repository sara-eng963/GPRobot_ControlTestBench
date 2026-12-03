function [tStart,tEnd,goal,isLast] = trajectory_segment_info(segment)

ref = evalin('base','trajectoryReference');

assert(segment >= 1 && segment < numel(ref.edges));

tStart = ref.edges(segment);
tEnd = ref.edges(segment+1);

[goal,~,~] = evaluate_trajectory_reference(tEnd);

isLast = segment == numel(ref.edges)-1;
end
