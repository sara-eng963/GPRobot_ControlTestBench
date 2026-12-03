%% Parameter estimation — excitation profile integration test
% Run from the MATLAB Command Window after saving the testbench.
% Tests all 3 actuators x 5 velocity profiles using the simulated fixture.
% This is a functional integration test, not a hardware acceptance test.

exTestDir = fileparts(mfilename('fullpath'));
exCIDir = fileparts(exTestDir);
exDir = fullfile(exCIDir,'ParameterEstimation');
mdl = 'ParameterEstimation_Testbench';
addpath(exDir,fullfile(exCIDir,'ServoModels'));
exMotorDir = fullfile(exCIDir,'EstablishedAlgorithms','MotorParameters');
if isfolder(exMotorDir), addpath(exMotorDir); end
run(fullfile(exDir,'init_estimation.m'));
load_system(fullfile(exDir,[mdl '.slx']));
assert(strcmp(get_param(mdl,'Dirty'),'off'), ...
    'Save the testbench before running this test.');

exNames = {'M8010','M8025','M6030G9'};
exProfiles = {'Step','Staircase','Ramps','Sweep','Validation'};
exDuration = [3 14 12 20 12];
exPeak = [0.2 0.3 0.3 0.2 0.3];
exOK = false(3,5);
exMetrics = nan(3,5,4); % velocity min/max, peak torque, velocity RMSE
exTimeTol = 1e-8;

fprintf('\n=== PARAMETER ESTIMATION: EXCITATION INTEGRATION ===\n');
fprintf('Load: J=%.3g kg*m^2 | B=%.3g Nm*s/rad\n',J_load,B_load);
fprintf('Command period: %.3f ms | Solver: ode23t | MaxStep: 100 us\n',1000*Ts_exp);
fprintf('Checks: profile, duration, logged reference, finite scalar signals\n');
fprintf('Tracking RMSE and peaks are descriptive, not acceptance limits.\n');
assert(abs(Ts_exp-0.002)<1e-12,'Unexpected command period.');

for motorType = 1:3
    for experimentType = 1:5
        fprintf('\n--- %s / E%02d %s ---\n',exNames{motorType}, ...
            experimentType,exProfiles{experimentType});
        try
            exChoice = [mdl '/ActuatorSelector/' exNames{motorType}];
            assert(strcmp(get_param([exChoice '/Actuator'],'ReferencedSubsystem'), ...
                [exNames{motorType} '_Actuator']), 'Wrong actuator reference.');
            assert(strcmp(strtrim(get_param(exChoice,'VariantControl')), ...
                sprintf('motorType == %d',motorType)), 'Wrong variant condition.');
            [t_exp,qd_cmd] = generate_excitation(experimentType,Ts_exp);
            T_exp = t_exp(end);
            assert(iscolumn(t_exp) && iscolumn(qd_cmd) && ...
                numel(t_exp)==numel(qd_cmd) && ...
                all(isfinite(t_exp)) && all(isfinite(qd_cmd)), 'Invalid profile.');
            assert(abs(t_exp(1))<exTimeTol && ...
                abs(T_exp-exDuration(experimentType))<exTimeTol && ...
                numel(t_exp)==round(T_exp/Ts_exp)+1 && ...
                all(abs(diff(t_exp)-Ts_exp)<exTimeTol), 'Incorrect time grid.');
            assert(abs(qd_cmd(1))<1e-10 && abs(qd_cmd(end))<1e-10 && ...
                abs(max(abs(qd_cmd))-exPeak(experimentType))<1e-3, ...
                'Unexpected profile endpoints or amplitude.');
            if experimentType==1
                assert(all(abs(qd_cmd-0.2*double(t_exp>=0.5 & t_exp<2))<1e-12), ...
                    'Original E01 command has changed.');
            else
                assert(any(qd_cmd>0) && any(qd_cmd<0),'Expected bidirectional command.');
            end
            qd_cmd_input.time = [];
            qd_cmd_input.signals.values = qd_cmd(:);
            qd_cmd_input.signals.dimensions = 1;
            lastwarn('');
            exOut = sim(mdl,'StopTime',num2str(T_exp,16), ...
                'Solver','ode23t','MaxStep','1e-4');
            [exWarning,exWarningID] = lastwarn;
            if ~isempty(exWarning)
                fprintf('Last MATLAB warning: %s\n',exWarningID);
            end
            assert(abs(exOut.tout(end)-T_exp)<exTimeTol,'Simulation ended early.');
            [exRT,exR] = exReadSignal(exOut.logsout,'qd_ref',T_exp);
            [exVT,exV] = exReadSignal(exOut.logsout,'qd_actual',T_exp);
            [~,exQ] = exReadSignal(exOut.logsout,'q_actual',T_exp); %#ok<NASGU>
            [~,exTau] = exReadSignal(exOut.logsout,'tau',T_exp);

            % Check the zero-order-held command halfway between sample edges,
            % avoiding floating-point ambiguity at discontinuities.
            [exRT,exIdx] = unique(exRT,'last');
            exR = exR(exIdx);
            exMid = t_exp(1:end-1)+Ts_exp/2;
            exLogged = interp1(exRT,exR,exMid,'previous');
            assert(all(isfinite(exLogged)) && ...
                max(abs(exLogged-qd_cmd(1:end-1)))<1e-8 && ...
                abs(exR(end)-qd_cmd(end))<1e-8,'Logged command differs from profile.');

            % Compare velocity to the held command on a uniform time grid.
            [exVT,exIdx] = unique(exVT,'last');
            exVUnique = exV(exIdx);
            exVelGrid = interp1(exVT,exVUnique,exMid,'linear');
            assert(all(isfinite(exVelGrid)),'Invalid interpolated velocity.');
            exRMSE = sqrt(mean((exVelGrid-qd_cmd(1:end-1)).^2));
            exMetrics(motorType,experimentType,:) = reshape( ...
                [min(exV),max(exV),max(abs(exTau)),exRMSE],1,1,4);
            fprintf('Duration: %.3f s | Command samples: %d\n',T_exp,numel(t_exp));
            fprintf('Velocity min/max: %+.6f / %+.6f rad/s\n',min(exV),max(exV));
            fprintf('Peak |torque|: %.6f Nm | Velocity RMSE: %.6f rad/s\n', ...
                max(abs(exTau)),exRMSE);
            fprintf('Final velocity: %+.6f rad/s\n',exV(end));
            exOK(motorType,experimentType) = true;
            fprintf('RESULT: PASS\n');
        catch exME
            fprintf('RESULT: FAIL - %s\n',exME.message);
        end
    end
end

% Restore the default experiment and motor selection even after case failures.
run(fullfile(exDir,'init_estimation.m'));
fprintf('\n=== EXCITATION TEST SUMMARY ===\n');
fprintf('%-10s %5s %5s %5s %5s %5s\n','Motor','E01','E02','E03','E04','E05');
for exK = 1:3
    fprintf('%-10s',exNames{exK});
    for exE = 1:5
        exStatus = 'FAIL';
        if exOK(exK,exE), exStatus = 'PASS'; end
        fprintf(' %5s',exStatus);
    end
    fprintf('\n');
end
fprintf('Passed: %d/15 | Failed: %d/15\n',nnz(exOK),nnz(~exOK));
if all(exOK(:))
    fprintf('FINAL RESULT: PASS\n');
else
    fprintf('FINAL RESULT: FAIL\n');
    error('PE:ExcitationTestFailed','One or more excitation cases failed.');
end

function [t,y] = exReadSignal(logs,name,T)
    ts = logs.getElement(name).Values;
    assert(isa(ts,'timeseries') && ~isempty(ts.Time), ...
        'Missing or empty signal: %s',name);
    t = ts.Time(:);
    y = ts.Data(:);
    assert(numel(t)==numel(y) && all(isfinite(t)) && ...
        all(isfinite(y)) && all(diff(t)>=0), 'Invalid scalar signal: %s',name);
    assert(abs(t(1))<1e-8 && abs(t(end)-T)<1e-8, ...
        'Incomplete time coverage: %s',name);
end
