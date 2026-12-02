function apply_experiment_configuration(cfg)
% Apply experiment selections from the Simulink configuration panel.

mdl = bdroot(cfg);

assert(strcmp(get_param(mdl,'SimulationStatus'),'stopped'), ...
    'Stop the simulation before changing configuration.');

% Read selected options
motor = get_param(cfg,'SelectedMotor');
experiment = get_param(cfg,'SelectedExperiment');

motorNames = {'M8010','M8025','M6030G9'};

motorID = find(strcmp(motorNames,motor),1);
experimentID = str2double(experiment(2:3));

assert(~isempty(motorID),'Invalid motor selection');
assert(ismember(experimentID,1:5),'Invalid experiment');

% Initialize motor parameters and controller gains
evalin('base','init_estimation');

% Apply selected configuration
assignin('base','motorType',motorID);
assignin('base','experimentType',experimentID);

% Generate excitation
Ts = evalin('base','Ts_exp');
[t,qd] = generate_excitation(experimentID,Ts);

input.time = [];
input.signals.values = qd(:);
input.signals.dimensions = 1;

% Update simulation variables
assignin('base','t_exp',t);
assignin('base','qd_cmd',qd);
assignin('base','T_exp',t(end));
assignin('base','qd_cmd_input',input);

fprintf('\n=== EXPERIMENT CONFIGURATION ===\n');
fprintf('Motor      : %s\n',motor);
fprintf('Excitation : %s\n',experiment);
fprintf('Duration   : %.2f s\n',t(end));
fprintf('Samples    : %d\n',numel(t));
fprintf('Peak speed : %.3f rad/s\n',max(abs(qd)));
evalin('base','clear pe_gui_out');
fprintf('CONFIGURATION READY\n');
set_param(mdl,'SimulationCommand','update');

end