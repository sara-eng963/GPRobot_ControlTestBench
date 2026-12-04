# Performance evaluation M2–M4

M2–M4 adds a reusable offline metric library, a testbench Dataset adapter, and synthetic verification and reporting. The target started at audit commit `74fe3fdcac5510a39f1086ccf8d6592274317aee` and pins source revision `1bfef83e0a4f98856c97af7a9b7700a4e1f5dc25`. The M1 [signal register](PERFORMANCE_SIGNAL_REGISTER.csv), [data contract](PERFORMANCE_DATA_CONTRACT.md) and [manual instrumentation guide](PERFORMANCE_INSTRUMENTATION_GUIDE.md) remain the acquisition references.

## Electrical host instrumentation milestone

Read-only inspection verified saved logging marks, source paths, output ports and unique expected Dataset names for all **24 required channels**. The optional Digital Clock channel `simulation_time_s` is intentionally omitted. Trial alignment uses native Dataset timestamps and the separate clamped `reference_time_s` signal. Runtime verification remains pending for actual Dataset membership, widths, units, timestamps, frame and sign conventions, and coverage through settling and the observation tail. Motor-specific electrical measurements remain deferred until the revised motor model provides verified measurement boundaries. [Saved verification matrix and first-trial procedure](PERFORMANCE_FIRST_TRIAL.md)

The saved models preserve the legacy names. `fullSystemPerformanceMetadata` maps `teach_q_cmd`, `teach_qd_internal`, `live_execution_status`, `live_approach_ready`, and `live_playback_time` to the corresponding canonical command and state channels. Five focused MATLAB R2025b offline checks passed for synthetic Dataset capture, metadata preservation and idempotence, alias conflicts, and the explicit transform and rotation-convention requirements.

Saved instrumentation decimation is 1. The host model-wide point limit is off, and several per-signal instrumentation records retain `MaxPoints=1024`. Their effect on Dataset retention remains unverified. Check the effective logging settings and the actual first and last timestamps in the pilot Dataset. The host resave regenerated Logic Analyzer trace IDs. Verify saved trace associations before reusing historical layouts or comparisons. [Logging settings by channel](PERFORMANCE_FIRST_TRIAL.md#saved-instrumentation-audit)

## Metric definitions and boundaries

Calculations use SI. The reports convert position to mm, angular components to degrees, and Cartesian speed to mm/s. RMS uses trapezoidal time weighting on adjacent valid samples. A gap contributes no interval. For an error vector, the signed component mean and the RMS/peak of the norm answer different questions.

| Group | Implemented quantities |
| --- | --- |
| A. Path | Closest point on a finite line, directed arc, closed circle or explicit polyline. The projected arc-length history gives span coverage, backward travel and ordering. Time-matched error compares actual TCP with the ideal continuous reference at the logged clamped `t_ref`. ISO §8.2/8.3 uses intersections of the attained polyline with normal planes at declared command stations. At each station with barycentre (G), `ATp = max_i norm(G_i - p_i)` and `RTp = max_i(mean(d_i) + 3 sampleSD(d_i))`, where (d_i) is the radial distance to the barycentre across runs and (s_d) is sample SD. The circular search uses the local radial half-plane to remove the diametrically opposite crossing. Multiple local hits, missing hits, backwards hits and out-of-order stations reject the result. Sharp-corner planes need a selected incoming/outgoing test. |
| B. Pose | ISO §7.2 gives signed XYZ bias, `APp = norm(mean(p) - p_command)`, and `RPp = mean(d) + 3 sampleSD(d)`. Only valid settled windows enter the repeated calculation. Wrapped intrinsic ZYX yaw-pitch-roll is reported in roll/pitch/yaw component order with circular mean and ±3 sample SD. Near gimbal lock, indeterminate component means and ambiguous half-turn interpolation are flagged. Overall SO(3) angular error uses the relative rotation and remains available for valid rotations at a component singularity. |
| C. Velocity | ISO §8.6 compares the central 25–75% of a line during stable commanded speed. `AV = 100 (mean(v) - v_command) / v_command`, `RV = 300 sampleSD(run mean speeds) / v_command`, and `FV = max(run maximum speed - run minimum speed)`. The observed means here are time-weighted on the recorded support. Insufficient central cruise gives an unavailable result. Engineering outputs add signed seam-tangent speed plus scalar and vector errors over execution. |
| D. Stabilization | ISO §7.4/7.5 uses the observed settled position from a declared final window. The algorithm finds sphere crossings on the attained piecewise-linear segments. Stabilization is final sustained entry minus first entry. Overshoot is the maximum distance to the attained position after first entry if a later band exit occurs. A monotonic entry gives zero. Inadequate tail coverage and timeout keep these results unavailable. Commanded-endpoint error, planned-end-to-observed-completion duration and residual speed are reported separately. |
| E. Reorientation/corners | ISO §8.4 reuses (AT_p) for comparable constant- and changing-orientation repeats. For §8.5, (CR) is the worst repeat's minimum distance to the corner. (CO) uses the maximum perpendicular deviation within the finite outgoing slab on the outward side, defined by incoming direction projected perpendicular to the outgoing leg. Local windows limit both computations. Corner speed reduction and speed at the intended stop are engineering outputs. Stop-at-corner trials and formal continuous-path corner tests have distinct labels. |
| F. Welding | Engineering seam frame uses directed tangent (t), an explicitly supplied normal projected perpendicular to (t), and lateral `cross(n,t)`. Lateral and normal errors use the closest seam point and longitudinal error uses the timed ideal point. A forward tool electrode axis gives signed transverse and longitudinal angles via atan2 against (-n). Work/travel error requires signed targets with this same convention. CTWD is the forward ray length from the stated contact-tip offset to a valid intersection inside a bounded planar workpiece polygon. Parallel rays and misses are unavailable. Planned and observed weld windows stay separate. |
| G. Joints and actuators | Position and velocity tracking use actual selected position and limited velocity commands. Ratings require provenance. Report sampled acceleration/jerk separately from nominal analytic Hermite interval jerk (6d/h^3) and changes between one-sided accelerations. Saturation uses explicit paired pre/post requests and a supplied numerical comparison tolerance. Joint power is torque times matching joint velocity. Electrical power uses sign-verified voltage/current from the same declared pair. Integrate positive, negative and net power independently, splitting linear power intervals at zero. Optional inverse dynamics is labeled model-estimated. Limits and the 1 m scaled Jacobian are recorded with planner feasibility and collision metadata. |

The ISO formulas above are implemented for declared datasets. Test geometry, loads, metrology, cycle counts, sampling and other ISO conditions still govern formal test execution. The synthetic example is an engineering verification, with no compliance or physical acceptance claim. [ISO 9283:1998](https://www.iso.org/standard/22244.html)

## MATLAB interfaces

Add `ControlIntegration/PerformanceAudit` to the MATLAB path from the testbench root. The adapter uses the existing scoped dependency resolver. An adjacent `Simulation-ControlGP-trajectory-integration` checkout at the exact pin is the default. Set `OPTIMIZED_TRAJECTORY_SOURCE_ROOT` or pass `sourceRoot` if the clone lives elsewhere.

| Interface | Role |
| --- | --- |
| `fullSystemPerformanceMetadata(meta)` | Apply the five saved electrical host Dataset aliases. Use the caller's verified Cartesian frame and rotation convention. |
| `capturePerformanceTrial(logsout,snapshot,meta[,matPath])` | Read supplied Dataset elements whose values are timeseries. Retain raw native times, shapes, values, provenance, availability and an immutable numerical reference copy. Record the observed span and names of omitted trial metadata. Never load, configure or run a model. |
| `evaluatePerformanceTrial(record[,options,folder])` | Align an episode, apply the execution masks and analytic reference, evaluate the pinned `pe.evaluateTrial`, then optionally export CSV/MAT/figure results. |
| `evaluatePerformanceCampaign(records,trialOptions,campaignOptions[,folder])` | Run independent repetitions with a common condition key, source/target revisions, mode and geometry. Configure commanded position, station locations/orientations and optional reorientation group labels. |
| `runPerformanceSyntheticDemo(folder[,sourceRoot])` | Create independent synthetic Dataset trials and export one full trial and a separate repeated campaign. |
| `runPerformanceOfflineVerification(folder[,sourceRoot])` | Run shared known-answer and target Dataset/report checks in a fresh local output folder. |

The shared `+pe` functions own geometry, statistics and metric math. `metricTable` and `exportEvaluation` own numeric reports, unavailable reasons and figures. `alignPerformanceSignal` owns native timing, duplicate handling and SO(3) interpolation. `alignPerformanceTrial` owns episodes, world-to-base conversion, clamp evaluation, masks and electrical pairing. Earlier `pe.evaluate`, `pe.fromSimulink` and reference-only workflows remain available.

## Evaluate future supplied logs

Supply an existing Dataset and capture the matching `trajectoryReference` and `trajectoryData` together. Store the active plan ID, verified target/source revisions, planner mode, repetitions, condition key, native units and frame conventions. Per-channel overrides may provide `datasetName`, `maxGap_s`, `orderedDuplicates` and physical boundary metadata. The default gap guard is three times the median observed native interval, recorded in coverage output. Use a justified explicit gap limit for an irregular logger. Native repeated timestamps are retained in the snapshot and resolved only during alignment. A replay/reference reset during active execution requires an explicit episode selection. Clear or select competing Dataset elements rather than treating duplicate names as one channel. Pose calculations require explicit band, search start and minimum observation duration, and the actual observed terminal transition. Use `reference_time_s` from the clamped sampler, not the historical bench clock. For world-frame data, supply `T_base_world`. Supply the rotation convention explicitly. Missing, conflicting, truncated and unmatched channels stay unavailable with reasons.

```matlab
addpath('ControlIntegration/PerformanceAudit')
snapshot = struct('trajectoryReference', capturedRef, 'trajectoryData', capturedPlan);
meta = fullSystemPerformanceMetadata(trialMetadata);
record = capturePerformanceTrial(logsout, snapshot, meta);
result = evaluatePerformanceTrial(record, evaluationOptions, "outputs/my_trial");
campaign = evaluatePerformanceCampaign(repeatedRecords, evaluationOptions, ...
    campaignOptions, "outputs/my_campaign");
```

Here `trialMetadata` includes `trialID`, `source`, `targetRevision`, `sourceRevision`, `plannerMode` and any verified signal metadata. Set `cartesianFrame` to `base` or `world` and `rotationConvention` to `tcp_to_frame` or `frame_to_tcp`. For terminal electrical measurements set `electricalBoundary` and attach an identical pair ID and boundary tag to both channels, with `passiveSignVerified=true` on current. Use the M1 field names and retain special campaign conditions explicitly. The exporter keeps numeric missing values distinct from measured zeros.

## Reproduce verification

In the target root with MATLAB R2025b:

```matlab
addpath('ControlIntegration/PerformanceAudit')
runPerformanceOfflineVerification("outputs/m24/reproduction")
runPerformanceSyntheticDemo("outputs/m24/standalone_demo")
```

To rerun the existing target MATLAB trajectory regression independently:

```matlab
addpath('ControlIntegration/Trajectory/OptimizedPlanner')
runStage02Verification(fullfile(fileparts(pwd),'Simulation-ControlGP-trajectory-integration'), ...
    fullfile(pwd,'outputs','m24','trajectory_regression'))
```

The existing source regression is `start_performance("tests")` from the pinned source root. The synthetic trial and campaign output folders each contain `metrics.csv`, `metric-availability.csv`, an evaluation MAT record, and a diagnostic figure when available. Single-trial output also includes execution events, signal coverage and its immutable trial record.

## Results

All **23 shared known-answer checks** and **19 Dataset/adapter/report checks** passed in MATLAB R2025b at the final pin. The existing source regression passed **8 groups**, including 9 legacy metric tests. The target MATLAB trajectory regression passed **30 integration**, **5 rejection**, **5 startup**, and the **29 Stage 1 compatibility/handover checks**. The existing regressions ran once during the implementation. The final focused run includes the circular-normal, attained-cruise, idle-replay and report changes. [Known answers](evidence/performance-evaluation/m24/known-answer.csv) · [Dataset checks](evidence/performance-evaluation/m24/adapter-checks.csv) · [Regression summary](evidence/performance-evaluation/m24/verification-summary.csv) · [Metric register](PERFORMANCE_METRIC_REGISTER.csv)

The 1 m synthetic line has **1.000 mm** seam RMS, **2.000°** overall orientation RMS and **−5.000%** cruise AV. Across three repeats the normal-plane positioning accuracy `ATp` is **2.000 mm**, and `RTp` is **3.065 mm**. The first trial's supplied completion event occurs **0.300 s** after the observed planned end. Its **50.010 mm** settled endpoint error comes from intentionally scaling the synthetic motion to 95% of nominal travel, independently of that event. The **90 mm** CTWD is defined by the synthetic surface and tip offset. The linear demo has no corner, real welding-active state, or validated motor ratings. Other known-answer fixtures exercise cornering, orientation changes, saturation, matching energy boundaries and missing inputs. [Single trial](evidence/performance-evaluation/m24/synthetic-trial-metrics.csv) · [Repeated campaign](evidence/performance-evaluation/m24/synthetic-campaign-metrics.csv) · [Signal coverage](evidence/performance-evaluation/m24/synthetic-signal-coverage.csv) · [Execution events](evidence/performance-evaluation/m24/synthetic-execution-events.csv)

During M2–M4 offline verification, no electrical model was loaded, compiled or simulated. Those byte-level checks matched **all 33 testbench and 12 shared-source SLX/MDL files** with their pre-instrumentation baselines. Physical feasibility, measured welding activation, real drive boundary calibration, repeatability under hardware conditions and model validation remain outside the synthetic results. Raw Dataset and MAT exports stay under the ignored local output folder. [M2–M4 model integrity evidence](evidence/performance-evaluation/m24/model-integrity.csv)
