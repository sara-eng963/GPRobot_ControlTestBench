# First electrical performance trial

## Saved instrumentation audit

Compared the manually edited models with testbench baseline `8b17bfc0dde66cfdbd931749d92807b5986cb90a` on `integration/optimized-trajectory`. The host enables Signal logging to `out.logsout` (Dataset of timeseries). The active `TrajectoryExecution` and `PositionController` diagrams also have Signal logging enabled in their saved configuration. All paths below are relative to their named model. For subdiagram rows, use the active host instance identified below.

The 24 **Marked** rows have matching saved instrumentation by block and output port. The unmarked Digital Clock is the optional simulation-time cross-check. The table gives the expected Dataset names and shapes. All marked rows save an instrumentation decimation of **1**. Signal-level decimation is explicitly 1 except on angular velocity, where only the instrumentation record supplies 1. The final column records saved instrumentation `MaxPoints`. The host model-wide point limit is off, and these ports have no explicit signal-level point-limit enable in the archive. Confirm effective limits and full timestamps in the pilot Dataset, particularly for rows with a saved 1024. An em dash denotes an absent setting. Actual Dataset membership, sample dimensions, units, cadence and coverage remain **pending runtime verification**.

| Model / block | Out | Saved logging | Expected Dataset name | Expected sample | Unit | Saved MaxPoints |
|---|---:|---|---|---|---|---:|
| Host / Zero-Order Hold2 | 1 | Marked | `tcp_position_m` | XYZ (3) | m | 1024 |
| Host / Zero-Order Hold3 | 1 | Marked | `tcp_rotation` | 3×3 | 1 | 1024 |
| Host / Subsystem Reference3 | 6 | Marked | `tcp_linear_velocity_m_s` | XYZ (3) | m/s | 1024 |
| Host / Subsystem Reference3 | 7 | Marked | `tcp_angular_velocity_rad_s` | XYZ (3) | rad/s | 1024 |
| Host / Zero-Order Hold | 1 | Marked | `joint_position_rad` | J1–J6 (6) | rad | 1024 |
| Host / Zero-Order Hold1 | 1 | Marked | `joint_velocity_rad_s` | J1–J6 (6) | rad/s | 1024 |
| Host / Subsystem Reference3 | 3 | Marked | `joint_acceleration_rad_s2` | J1–J6 (6) | rad/s² | 1024 |
| TrajectoryExecution / TrajectoryReference | 1 | Marked | `joint_nominal_position_rad` | 6×1 | rad | 0 |
| TrajectoryExecution / TrajectoryReference | 2 | Marked | `joint_nominal_velocity_rad_s` | 6×1 | rad/s | 0 |
| TrajectoryExecution / TrajectoryReference | 3 | Marked | `joint_nominal_acceleration_rad_s2` | 6×1 | rad/s² | 0 |
| TrajectoryExecution / SettlingMonitor | 3 | Marked | `reference_time_s` | scalar | s | 0 |
| Host / CommandSelector | 1 | Marked | `teach_q_cmd` | 6×1 | rad | 0 |
| PositionController / Position Gain | 1 | Marked | `joint_velocity_unlimited_rad_s` | 6×1 | rad/s | 0 |
| Host / Subsystem Reference6 | 1 | Marked | `teach_qd_internal` | 6×1 | rad/s | 0 |
| Host / Digital Clock | 1 | **Unmarked** | — (canonical `simulation_time_s`) | scalar | s | — |
| Host / PlaybackClock | 1 | Marked | `live_playback_time` | scalar | s | 1024 |
| Host / Subsystem Reference | 3 | Marked | `live_execution_status` | scalar | code | 1024 |
| Host / Subsystem Reference | 4 | Marked | `stop_requested` | scalar logical | 1 | 1024 |
| Host / ExecutionSupervisor | 1 | Marked | `effective_mode` | scalar | code | 0 |
| Host / RobotMode | 1 | Marked | `requested_mode` | scalar | code | 1024 |
| Host / ApproachController | 2 | Marked | `live_approach_ready` | scalar logical | 1 | 1024 |
| Host / TrajectoryInterface / Trajectory Planner | 3 | Marked | `play_allowed` | scalar logical | 1 | 1024 |
| Host / ExecutionStatusMonitor | 1 | Marked | `execution_state` | scalar int32 | code | 1024 |
| Host / ExecutionSupervisor | 3 | Marked | `execution_fault` | scalar logical | 1 | 1024 |
| Host / ServoBank | 1 | Marked | `gearbox_torque_to_plant_Nm` | 6×1 | N·m | 1024 |

`Host` is `FullSystem_Electrical_Testbench`. Its `Subsystem Reference`, `Subsystem Reference3`, and `Subsystem Reference6` instantiate `TrajectoryExecution`, `RobotPlant`, and `PositionController` in `ControlIntegration/Models`. The plant's World-frame sensor sends linear velocity through converter SID 201 explicitly in `m/s` to output 6, and angular velocity through SID 199 explicitly in `rad/s` to output 7. Both host wires terminate at their matching Terminators. The two appended outputs are the only saved interface additions. Existing connection endpoints and the outer gain and limits (`Kp_position`, `±qd_position_max`) match the baseline.

Saved names for the required marked ports are unique. Baseline legacy logging names remain present, including alternate joint taps with different names. The planner chart still calls `plan_taught_trajectory` with the recorded pose arrays. The saved wire from `SettlingMonitor` out 3 still feeds `TrajectoryReference` in 1, and its chart calls `evaluate_trajectory_reference(t_ref)`. Nominal position and acceleration keep their existing destinations and nominal velocity remains terminated in the subdiagram. As in the compatibility audit, the host resave regenerated stored Logic Analyzer IDs. Verify any historical layout used for the pilot.

If you want the optional simulation-clock cross-check, manually mark **Host / Digital Clock**, out 1, with custom name `simulation_time_s`, decimation 1 and no last-point limit. Dataset timestamps already provide analysis time. Before the pilot, check the logging selector for the active subdiagram taps and disable any effective last-point limits on trial channels.

## Run the first trial manually

1. In MATLAB R2025b, confirm the adjacent source checkout matches the current [dependency manifest](ControlIntegration/Trajectory/OptimizedPlanner/dependency-manifest.json). From the testbench root, run the existing startup command. Confirm optimized mode in `trajectoryPlanner.mode`.

   ```matlab
   cd ControlIntegration
   init_fullsystem
   open_system('FullSystem_Electrical_Testbench')
   ```

2. Start the simulation in IDLE. Select TEACHING and Straight Line, clear waypoints, and record two nearby reachable poses with nearly fixed orientation, away from joint limits and obstacles. Return to IDLE and generate the plan. Confirm Plan Ready, playback permission, and the accepted plan's validation and ID. Choose a new pair if the planner rejects the request. Preserve the accepted plan before selecting PLAYBACK, and keep a single plan and playback episode per acquisition.

   ```matlab
   snapshot = struct('trajectoryReference',trajectoryReference,'trajectoryData',trajectoryData);
   assert(isequal(string(snapshot.trajectoryReference.planID),string(snapshot.trajectoryData.planID)))
   snapshot.trajectoryReference.playback = struct('knots',trajectoryReference.playback.knots);
   ```

3. Record through approach, playback, settling, and the agreed observation tail after the terminal event. Confirm raw status 3 for completion or 4 for timeout, using `stop_requested` and supervisor state to corroborate it. The host has infinite Stop Time. Stop manually after the observation tail and record any operator mode change or abort. Capture the raw data before reinitializing or planning again. Populate `trialMeta` with `trialID`, `source`, `targetRevision`, `sourceRevision`, and `plannerMode`. Record the actual manual model hashes with the baseline revision, plan/test conditions, joint order, solver/logging settings and observation duration. Supply a verified `cartesianFrame` and `rotationConvention`, using `T_base_world` for world-frame logs. Check the frame and rotation direction against FK at a non-identity pose. Include physical measurement boundaries or ratings where verified.

   ```matlab
   logsout = out.logsout;
   folder = fullfile(pwd,'..','outputs','first-performance-trial','trial-001');
   assert(~isfolder(folder),'Choose a new output folder for each acquisition.')
   mkdir(folder)
   % trialMeta contains IDs, revisions, mode, conditions and verified frame metadata.
   save(fullfile(folder,'raw-trial.mat'),'logsout','snapshot','trialMeta','-v7.3')
   ```

4. Use the helper to add the five saved aliases to the trial metadata and capture the trial.

   ```matlab
   addpath(fullfile(pwd,'PerformanceAudit'))
   meta = fullSystemPerformanceMetadata(trialMeta);
   names = string(logsout.getElementNames());
   spec = performanceSignalSpec();
   expected = spec.Name(1:find(spec.Name=="gearbox_torque_to_plant_Nm",1));
   expected = setdiff(expected,["simulation_time_s","welding_active"],'stable');
   for k = 1:numel(expected)
       key = expected(k);
       name = key;
       if isfield(meta.signalMetadata,key) && isfield(meta.signalMetadata.(key),'datasetName')
           name = meta.signalMetadata.(key).datasetName;
       end
       assert(nnz(names==name)==1,'Missing or ambiguous Dataset element %s.',name)
   end
   record = capturePerformanceTrial(logsout,snapshot,meta);
   disp(record.availability(ismember(record.availability.Name,expected),:))
   for k = 1:numel(expected)
       key = expected(k);
       assert(isfield(record.signals,key),'Capture rejected %s. See availability.',key)
       channel = record.signals.(key);
       assert(all(isfinite(channel.values),'all') && all(diff(channel.t_s)>=0), ...
           'Nonfinite values or time reversal in %s.',key)
       fprintf('%s  %.6f–%.6f s, %d samples\n',key,channel.t_s(1),channel.t_s(end),numel(channel.t_s))
   end
   ```

5. Confirm actual source block paths and port indexes from `record.signals.(key).provenance`, and review native widths, matrix pages, units, gaps and duplicate timestamps. Confirm valid overlapping coverage from approach through the recorded tail, and compare elapsed playback with the clamped clock. Start with an empty options struct. For stabilization metrics, set `evaluationOptions.settling` with the declared `band_m`, `searchStart_s` (simulation time), `tail_s`, and `finalWindow_s`. Keep `raw-trial.mat` and exported data local. [Evaluation report](PERFORMANCE_EVALUATION_REPORT.md)

   ```matlab
   evaluationOptions = struct();  % Add verified metric options here.
   [result,aligned] = evaluatePerformanceTrial(record,evaluationOptions,fullfile(folder,'evaluation'));
   disp(aligned.execution)
   disp(aligned.coverage)
   ```

   The evaluation folder contains the trial/evaluation MAT files, metric and availability CSVs, signal coverage, execution events, and a path figure when the data support it. Review missing or partial metrics against the coverage and terminal event before interpreting the results.
