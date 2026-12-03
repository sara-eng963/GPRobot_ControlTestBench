%% POSITION CONTROL PARAMETERS

% Joint position limits from the testbench URDF.
limitRobot = importrobot(urdfPath,'DataFormat','row');

jointLimits = zeros(0,2);

for k = 1:numel(limitRobot.Bodies)
    joint = limitRobot.Bodies{k}.Joint;
    if ~strcmp(joint.Type,'fixed')
        jointLimits(end+1,:) = joint.PositionLimits;
    end
end

assert(isequal(size(jointLimits),[6 2]));

q_min = jointLimits(:,1);
q_max = jointLimits(:,2);

% Outer position-loop gains [1/s].
Kp_position = 2*ones(6,1);

% Simulation commissioning velocity limits [rad/s].
qd_position_max = 0.15*ones(6,1);

fprintf('POSITION CONTROL INITIALIZED\n');
