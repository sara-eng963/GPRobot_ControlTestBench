%% Parameter estimation — electrical logging regression
% Run from the MATLAB Command Window after saving the shared actuator files.
% E01, simulated fixture only. Electrical peak baselines: 2026-12-02.

elTestDir = fileparts(mfilename('fullpath'));
elCIDir = fileparts(elTestDir);
elDir = fullfile(elCIDir,'ParameterEstimation');
mdl = 'ParameterEstimation_Testbench';
addpath(elDir,fullfile(elCIDir,'ServoModels'));
elMotorDir = fullfile(elCIDir,'EstablishedAlgorithms','MotorParameters');
if isfolder(elMotorDir), addpath(elMotorDir); end
run(fullfile(elDir,'init_estimation.m'));
load_system(fullfile(elDir,[mdl '.slx']));
assert(strcmp(get_param(mdl,'Dirty'),'off'),'Save the testbench first.');
assert(abs(J_load-0.05)<1e-12 && abs(B_load-0.02)<1e-12 && ...
    abs(Ts_exp-0.002)<1e-12 && experimentType==1 && ...
    abs(T_exp-3)<1e-12,'E01 baseline configuration changed.');
assert(numel(t_exp)==1501 && numel(qd_cmd)==1501 && ...
    all(abs(qd_cmd(:)-0.2*double(t_exp(:)>=0.5 & t_exp(:)<2))<1e-12), ...
    'E01 command changed.');

elMotors = {'M8010','M8025','M6030G9'};
elSignals = {'qd_ref','qd_actual','q_actual','tau', ...
    'motor_speed','motor_current','motor_voltage_cmd','motor_torque_ref'};
elUnits = {'rad/s','rad/s','rad','Nm','rad/s','A','V','Nm'};
% Columns: motor speed, measured current, voltage command, torque request.
elBaseline = [18.054327 0.057146 3.792009 0.012350;
              18.082399 0.092131 5.575740 0.029304;
               1.964359 0.057286 0.414601 0.012292];
elTol = 0.05; % provisional regression tolerance, not hardware accuracy
elOK = false(3,8);

fprintf('\n=== PARAMETER ESTIMATION: ELECTRICAL LOGGING REGRESSION ===\n');
fprintf('E01 | 3 s | J=%.3f kg*m^2 | B=%.3f Nm*s/rad\n',J_load,B_load);
fprintf('Solver: ode23t | MaxStep: 100 us | Electrical peak drift limit: %.0f%%\n',100*elTol);
fprintf('Checks: unique signal, finite scalar data, time coverage, electrical peak drift.\n');

for motorType = 1:3
    fprintf('\n--- %s ---\n',elMotors{motorType});
    try
        elAct = [elMotors{motorType} '_Actuator'];
        load_system(elAct);
        assert(strcmp(get_param(elAct,'Dirty'),'off'), ...
            'Save the actuator before running this test: %s',elAct);
        elChoice = [mdl '/ActuatorSelector/' elMotors{motorType}];
        assert(strcmp(get_param([elChoice '/Actuator'],'ReferencedSubsystem'),elAct), ...
            'Incorrect actuator reference.');
        assert(strcmp(strtrim(get_param(elChoice,'VariantControl')), ...
            sprintf('motorType == %d',motorType)),'Incorrect variant condition.');
        lastwarn('');
        elOut = sim(mdl,'StopTime','3','Solver','ode23t','MaxStep','1e-4');
        [elWarn,elWarnID] = lastwarn;
        if ~isempty(elWarn), fprintf('Last MATLAB warning: %s\n',elWarnID); end
        assert(abs(elOut.tout(end)-3)<1e-8,'Simulation ended early.');
        elLogs = elOut.logsout;
        elNames = elLogs.getElementNames;
    catch elME
        fprintf('MOTOR RESULT: FAIL - %s\n',elME.message);
        continue;
    end

    for elK = 1:numel(elSignals)
        elName = elSignals{elK};
        try
            assert(nnz(strcmp(elNames,elName))==1,'Missing or ambiguous signal.');
            elTS = elLogs.getElement(elName).Values;
            assert(isa(elTS,'timeseries') && ~isempty(elTS.Time),'Missing time series.');
            elT = elTS.Time(:);
            elY = elTS.Data(:);
            assert(numel(elT)==numel(elY) && all(isfinite(elT)) && ...
                all(isfinite(elY)) && all(diff(elT)>=0),'Invalid scalar data.');
            % Allow up to one command period at the final discrete sample.
            assert(abs(elT(1))<1e-8 && abs(elT(end)-3)<=Ts_exp+1e-8, ...
                'Incomplete time coverage.');
            elPeak = max(abs(elY));
            fprintf('%-20s | N=%6d | min=%+.6f | max=%+.6f %s', ...
                elName,numel(elY),min(elY),max(elY),elUnits{elK});
            if elK>=5
                elBase = elBaseline(motorType,elK-4);
                elDrift = abs(elPeak-elBase)/elBase;
                fprintf(' | peak drift %.3f%%',100*elDrift);
                assert(elDrift<=elTol,'Electrical peak outside regression tolerance.');
            end
            fprintf(' | PASS\n');
            elOK(motorType,elK) = true;
        catch elME
            fprintf('\n%-20s FAIL - %s\n',elName,elME.message);
        end
    end
    fprintf('Signals passed: %d/8\n',nnz(elOK(motorType,:)));
end

% Restore default experiment selection, independently of GUI settings.
run(fullfile(elDir,'init_estimation.m'));
fprintf('\n=== ELECTRICAL LOGGING SUMMARY ===\n');
for elK = 1:3
    elStatus = 'FAIL';
    if all(elOK(elK,:)), elStatus = 'PASS'; end
    fprintf('%-10s %d/8 | %s\n',elMotors{elK},nnz(elOK(elK,:)),elStatus);
end
fprintf('Signals passed: %d/24 | Failed: %d/24\n',nnz(elOK),nnz(~elOK));
if all(elOK(:))
    fprintf('FINAL RESULT: PASS\n');
else
    fprintf('FINAL RESULT: FAIL\n');
    error('PE:ElectricalLoggingFailed','One or more electrical logging checks failed.');
end
