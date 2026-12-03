%% Parameter estimation testbench — actuator regression
% Run from MATLAB Command Window. Tests simulation behavior, not hardware.
% Baseline: 2026-12-02, 0.2 rad/s pulse, J_load=0.05, B_load=0.02.
% Requires the saved three-variant testbench and original motor init files.

peTestDir = fileparts(mfilename('fullpath'));
peCIDir = fileparts(peTestDir);
peDir = fullfile(peCIDir,'ParameterEstimation');
mdl = 'ParameterEstimation_Testbench';
addpath(fullfile(peCIDir,'ServoModels'));

% Use the packaged original motor parameter files.
peMotorDir = fullfile(peCIDir,'EstablishedAlgorithms','MotorParameters');
if isfolder(peMotorDir)
    addpath(peMotorDir);
end
run(fullfile(peDir,'init_estimation.m'));
load_system(fullfile(peDir,[mdl '.slx']));
assert(strcmp(get_param(mdl,'Dirty'),'off'), ...
    'Save the testbench before running the regression.');

% Freeze the experiment: changed test conditions need a new baseline.
assert(abs(J_load-0.05)<1e-12 && abs(B_load-0.02)<1e-12 && ...
       abs(Ts_exp-0.002)<1e-12, 'Regression load or sample time changed.');
assert(abs(t_exp(1))<1e-12 && abs(t_exp(end)-3)<1e-12 && ...
    all(abs(diff(t_exp)-0.002)<1e-12) && ...
    numel(qd_cmd)==numel(t_exp) && ...
    all(abs(qd_cmd(:)-0.2*double(t_exp(:)>=0.5 & t_exp(:)<2))<1e-12), ...
    'Regression excitation changed.');

peNames = {'M8010','M8025','M6030G9'};
% Columns: peak velocity [rad/s], peak absolute output torque [Nm],
% final velocity [rad/s]. Reference values are from the recorded run.
peBaseline = [0.222895, 0.173457, -0.007332;
              0.223242, 0.173606, -0.007402;
              0.218262, 0.097408, -0.006261];
peRelativeTol = 0.05;       % 5% peak metric drift (provisional)
peFinalTol = 0.001;         % rad/s absolute final-velocity drift
pePassed = false(1,3);
peObserved = nan(3,3);
peOvershoot = nan(1,3);
peSelector = [mdl '/ActuatorSelector'];

fprintf('\n=== PARAMETER ESTIMATION: ACTUATOR REGRESSION ===\n');
fprintf('Load: J=%.3f kg*m^2 | B=%.3f Nm*s/rad\n',J_load,B_load);
fprintf('Input: 0.2 rad/s, 0.5--2.0 s | Duration: 3 s\n');
fprintf('Solver: ode23t | MaxStep: 100 us | Command grid: 2 ms\n');
fprintf('Limits: peak drift <= %.0f%% | final velocity drift <= %.3g rad/s\n', ...
    100*peRelativeTol,peFinalTol);

for motorType = 1:3
    fprintf('\n--- %s (motorType=%d) ---\n',peNames{motorType},motorType);
    try
        peChoice = [peSelector '/' peNames{motorType}];
        assert(strcmp(get_param([peChoice '/Actuator'],'ReferencedSubsystem'), ...
            [peNames{motorType} '_Actuator']), 'Wrong actuator reference.');
        assert(strcmp(strtrim(get_param(peChoice,'VariantControl')), ...
            sprintf('motorType == %d',motorType)), 'Wrong variant condition.');

        % Keep Simulink diagnostics enabled (M6030G9 has a known loop).
        lastwarn('');
        peOut = sim(mdl,'StopTime','3','Solver','ode23t','MaxStep','1e-4');
        [peWarn,peWarnID] = lastwarn;
        if ~isempty(peWarn)
            fprintf('Last MATLAB warning: %s\n',peWarnID);
        end

        peV = peReadSignal(peOut.logsout,'qd_actual');
        peQ = peReadSignal(peOut.logsout,'q_actual'); %#ok<NASGU>
        peT = peReadSignal(peOut.logsout,'tau');
        peR = peReadSignal(peOut.logsout,'qd_ref');
        assert(abs(max(peR)-0.2)<1e-9 && abs(peR(end))<1e-9, ...
            'Unexpected logged velocity reference.');

        peObserved(motorType,:) = [max(peV),max(abs(peT)),peV(end)];
        peOvershoot(motorType) = 100*(max(peV)-0.2)/0.2;
        peDrift = abs(peObserved(motorType,:)-peBaseline(motorType,:));
        pePeakDrift = 100*peDrift(1:2)./abs(peBaseline(motorType,1:2));
        fprintf('Peak velocity : % .6f rad/s | drift %.3f%%\n', ...
            peObserved(motorType,1),pePeakDrift(1));
        fprintf('Overshoot     : %.2f%%\n',peOvershoot(motorType));
        fprintf('Peak |torque| : % .6f Nm    | drift %.3f%%\n', ...
            peObserved(motorType,2),pePeakDrift(2));
        fprintf('Final velocity: % .6f rad/s | drift %.6f rad/s\n', ...
            peObserved(motorType,3),peDrift(3));
        fprintf('Execution / finite signals / time coverage: PASS\n');

        assert(all(pePeakDrift<=100*peRelativeTol) && peDrift(3)<=peFinalTol, ...
            'Response metrics outside regression tolerances.');
        pePassed(motorType) = true;
        fprintf('RESULT: PASS\n');
    catch peME
        fprintf('RESULT: FAIL — %s\n',peME.message);
    end
end

motorType = 1;  % Restore default selection.
fprintf('\n=== REGRESSION SUMMARY ===\n');
fprintf('%-10s %12s %12s %12s %12s %8s\n', ...
    'Motor','Peak rad/s','Overshoot %','Peak Nm','Final rad/s','Result');
for peK = 1:3
    peStatus = 'FAIL';
    if pePassed(peK), peStatus = 'PASS'; end
    fprintf('%-10s %12.6f %12.2f %12.6f %12.6f %8s\n', ...
        peNames{peK},peObserved(peK,1),peOvershoot(peK), ...
        peObserved(peK,2),peObserved(peK,3),peStatus);
end
fprintf('Passed: %d/3 | Failed: %d/3\n',sum(pePassed),sum(~pePassed));
if all(pePassed)
    fprintf('FINAL RESULT: PASS\n');
else
    fprintf('FINAL RESULT: FAIL\n');
    error('PE:RegressionFailed','One or more actuator regression cases failed.');
end

%% Local signal validation
function data = peReadSignal(logs,name)
    ts = logs.getElement(name).Values;
    assert(isa(ts,'timeseries') && ~isempty(ts.Time), ...
        'Missing or empty signal: %s',name);
    data = ts.Data(:);
    time = ts.Time(:);
    assert(numel(data)==numel(time) && all(isfinite(data)) && ...
        all(isfinite(time)) && all(diff(time)>=0), ...
        'Invalid scalar signal or time vector: %s',name);
    assert(abs(time(1))<1e-9 && abs(time(end)-3)<1e-9, ...
        'Incomplete time coverage: %s',name);
end
