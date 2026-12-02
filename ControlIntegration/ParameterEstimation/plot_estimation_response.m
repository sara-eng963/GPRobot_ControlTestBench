function plot_estimation_response(out)
% Visualize mechanical and electrical actuator responses.

logs = out.logsout;

figure('Name','Actuator Experiment Results', ...
    'NumberTitle','off');

tiledlayout(4,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

%% Joint velocity tracking

nexttile;

ref = logs.getElement('qd_ref').Values;
vel = logs.getElement('qd_actual').Values;

stairs(ref.Time,ref.Data,'--','LineWidth',1.2);
hold on;
plot(vel.Time,vel.Data,'LineWidth',1.3);

grid on;
title('Joint Velocity Tracking');
ylabel('rad/s');
xlabel('Time [s]');
legend('Reference','Actual');

%% Remaining logged signals

signals = {
    'q_actual',          'Joint Position',          'rad'
    'tau',               'Gearbox Output Torque',   'Nm'
    'motor_speed',       'Motor Speed',             'rad/s'
    'motor_current',     'Motor Current',           'A'
    'motor_voltage_cmd', 'Motor Voltage Command',   'V'
    'motor_torque_ref',   'Requested Motor Torque',  'Nm'
};

for k = 1:size(signals,1)

    nexttile;

    s = logs.getElement(signals{k,1}).Values;

    plot(s.Time,s.Data,'LineWidth',1.2);

    grid on;
    title(signals{k,2});
    ylabel(signals{k,3});
    xlabel('Time [s]');

end

sgtitle('Actuator Parameter Estimation');

end