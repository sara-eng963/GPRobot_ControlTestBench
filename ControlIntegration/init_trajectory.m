%% POSITION TRAJECTORY INITIALIZATION

init_robot;

robot = importrobot(urdfPath,'DataFormat','row');
robot.Gravity = gravity;

Ts = 0.002;
Kv_servo = [15;20;12;0.8;0.5;0.2];
addpath(fullfile(integrationDir,'Trajectory','OptimizedPlanner'));
trajectoryPlanner = stage02TrajectorySettings();
trajectoryPlannerError = "";

%% Initialize inactive position reference

qStart = initialQ(:);

trajectoryReference = struct();
trajectoryReference.t = [0;Ts];
trajectoryReference.q = [qStart qStart];
trajectoryReference.qd = zeros(6,2);
trajectoryReference.qdd = zeros(6,2);
trajectoryReference.edges = [0 Ts];
trajectoryReference.validationStatus = "INACTIVE";

trajectoryDuration = Ts;

trajectoryData = [];

%% Compatibility signals

tRef = trajectoryReference.t;
qRef = trajectoryReference.q;
qdRef = trajectoryReference.qd;
qddRef = trajectoryReference.qdd;

q_ref_ts = timeseries(qRef.',tRef);
qd_ref_ts = timeseries(qdRef.',tRef);
qdd_ref_ts = timeseries(qddRef.',tRef);

%% Final endpoint settling parameters

settlingPositionTol = 0.00035;
settlingVelocityTol = 0.003;
settlingDwell = 0.05;
settlingTimeout = 1.25;

q_goal = qStart;

% Temporary compatibility with existing subsystem ports.
waypointTimes = Ts;
waypointGoals = qStart;
numWaypoints = 1;

fprintf('POSITION TRAJECTORY INTERFACE INITIALIZED\n');
fprintf('Awaiting operator planning request.\n');
