%% PARAMETER ESTIMATION - EXPERIMENT CONFIGURATION

% Motor selection
% 1 = M8010
% 2 = M8025
% 3 = M6030G9

motorType = 1;

% Preliminary external test fixture parameters
J_load = 0.05;     % kg*m^2
B_load = 0.02;     % Nm*s/rad

%% Motor initialization

M8010_init;
M8025_init;
M6030G9_init;

%% Provisional velocity controller gains

% Preserve original M8010 baseline
Kp_base = 0.00076207895;
Ki_base = 0.0015241579;

% Motor-side equivalent inertia
Jeq_8010 = M8010.rotor_inertia + ...
    J_load / M8010.gear_ratio^2;

Jeq_8025 = M8025.rotor_inertia + ...
    J_load / M8025.gear_ratio^2;

% Initial inertia-based gain scaling
gainScale = Jeq_8025 / Jeq_8010;

peVelKp = [Kp_base, Kp_base * gainScale];
peVelKi = [Ki_base, Ki_base * gainScale];

% M6030G9 equivalent motor-side inertia
Jeq_6030 = M6030G9.rotor_inertia + ...
    J_load / M6030G9.gear_ratio^2;

gainScale_6030 = Jeq_6030 / Jeq_8010;

peVelKp(3) = Kp_base * gainScale_6030;
peVelKi(3) = Ki_base * gainScale_6030;

% Experiment sampling
Ts_exp = 0.002;

% Synthetic velocity step
t_exp = (0:Ts_exp:3)';

qd_cmd = zeros(size(t_exp));
qd_cmd(t_exp >= 0.5 & t_exp < 2) = 0.2;

qd_cmd_ts = timeseries(qd_cmd,t_exp);