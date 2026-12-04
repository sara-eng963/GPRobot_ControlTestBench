# Trajectory integration stage 02

This stage connects the optimized taught-path planner and float32 Hermite playback to the existing MATLAB interfaces. Source `Moallam456/Simulation-ControlGP` is pinned to [`2e0077249b710d521018683603b1be0587f0169f`](https://github.com/Moallam456/Simulation-ControlGP/commit/2e0077249b710d521018683603b1be0587f0169f) on its `integration/optimized-trajectory` branch. The target started at Stage 1 commit `e363a00b645a3f069280dfb2fefe9536030bc092`.

## Call chain and responsibilities

| Entry point | Before Stage 2 | With optimized mode selected |
| --- | --- | --- |
| `init_trajectory.m` | Initialize the inactive sampled reference | Initialize an inactive reference and the explicit planner mode, source checkout and continuity safeguard |
| `plan_taught_trajectory(type,n,Q,P,R)` | Dispatch to the established planner and publish its sampled arrays | Convert using `stage01TaughtRequest`, call the pinned shared `planPositionBaseline`, validate, package with `stage01TrajectoryReference`, then publish |
| `evaluate_trajectory_reference(t_ref)` | Linearly interpolate stored sampled arrays | Evaluate a float32 active-interval cubic using the published knots and stored slopes |
| `trajectory_segment_info`, `trajectory_final_info` | Read reference edges and endpoint | Same interfaces with exact stop times and endpoint hold |

In the source, `planOrientedTaughtPath` assembles exact geometry, the existing S-curves and analytical IK. `prepareTaughtOrientation` and `evaluateTaughtOrientation` own the shared SO(3) law. `continuousCartesianReference` evaluates the same pose law between knots. `prepareOptimizedPlayback` performs prepublication checks and returns the quantized knot payload. The standalone demonstration and position-only request paths still use their original implementations.

In the target, `stage02TrajectorySettings` selects the MATLAB planner. `stage02OptimizedReference` uses the Stage 1 helpers and preserves `trajectoryData` aliases for tracking analysis. `publishTrajectoryReference` updates the existing base reference, duration, joint arrays and timeseries. The [dependency manifest](ControlIntegration/Trajectory/OptimizedPlanner/dependency-manifest.json) and scoped resolver bind the pinned files. No Simulink models, mechanical or motor assets, teaching, approach, admittance, or settling controllers were changed.

## Recorded poses and orientation

The original input has type, active waypoint count, `Q(6,M)` in rad, `P(3,M)` in base-frame metres, and `R(3,3,M)` as base-to-TCP rotations. The helper preserves all active entries and uses the first joint row as the IK seed. The reference keeps `t` as N×1, joint quantities as 6×N, and segment `edges` as a row. A scalar playback query returns 6×1 position, velocity and acceleration in rad, rad/s and rad/s².

For a line or a multi-segment leg, the orientation is the shortest geodesic `R(s) = R_i Exp(s Log(R_iᵀ R_(i+1)))`, equivalent to SLERP. The segment's own S-curve supplies `s`.

For arcs and circles, `G(s) = Rot(axis, sweep*s) R_1` is the path-induced rotation. The code locates recorded points by their signed angle in the circle's plane. At each anchor it forms the correction `C_i = G(s_i)ᵀ R_i`. Each correction segment is an SO(3) cubic evaluated by geodesic de Casteljau. Its inner controls are `C_i Exp(Δs ω_i/3)` and `C_(i+1) Exp(-Δs ω_(i+1)/3)`. A nonuniform weighted average of the adjacent log increments defines a shared tangent at each interior anchor. Circles repeat the initial orientation at closure and share the endpoint tangent across the seam. The result `G(s) C(s)` matches recorded anchors and has continuous angular velocity there. Ambiguous half-turns and infeasible poses are rejected explicitly.

## Playback and validation

Planning uses 50 ms knots, 2 ms command timing, 0.10 m/s desired TCP speed, and the original 0.25 m/s² and 1.00 m/s³ S-curve limits. The configurable 0.10 rad consecutive IK guard remains provisional. The active playback stores float32 knot arrays and zero slopes at intended stops. It prepares only the current interval's coefficients, restores stored position and velocity at exact knots, and holds the endpoint with zero velocity and acceleration. The evaluator clears its cursor on a new plan ID, backward query, non-optimized reference or MATLAB function reset. Repeated timestamps use the current interval. Exact off-grid stops remain in the reference.

Before publication, checks cover seed/first-pose agreement, proper recorded rotations, reachability at the recorded poses, complete analytical IK, finite arrays, strictly increasing times, branch increments, FK residuals and exact stop boundaries. Continuous Hermite extrema are checked against provisional joint positions and the pinned joint-specific catalogue velocity ceilings. The desired orientation matches taught rotations within 1e-8 rad, and the FK of Hermite playback at those anchors must stay within the existing 1e-4 rad angular tolerance. Collision checks sample planning knots, interval midpoints and orientation anchors. These checks leave continuous swept collision, physical limits and final settling on hardware to later validation. No retiming or adaptive sampling is applied.

Starting a new request removes the previously published motion reference. A rejected request leaves a two-knot static hold with zero derivatives, clears trajectory data, returns `ok=false`, and records the reason in `trajectoryPlannerError`. In optimized mode, reference metadata includes exact S-curve profiles and stop indices, desired Cartesian poses, plan ID, validation status, residuals, peak joint velocities, and collision coverage.

## Setup and reproduction

Check out the pinned source integration commit in `C:\GradProject\Simulation-ControlGP-trajectory-integration`, adjacent to the target checkout. For a different location, set `OPTIMIZED_TRAJECTORY_SOURCE_ROOT` to the separate source clone before initializing. Each optimized plan invocation verifies the source HEAD against the manifest. The test launcher additionally verifies that tracked source files are clean.

In MATLAB R2025b, run the existing target initialization and then call the existing taught planner with the recorded arrays.

```matlab
cd('C:/GradProject/GPRobot_ControlTestBench-integration/ControlIntegration')
init_trajectory
[ok, qStart] = plan_taught_trajectory(type, n, Q, P, R);
[q, qd, qdd] = evaluate_trajectory_reference(t_ref);
```

Choose the established planner for the next request with `trajectoryPlanner.mode = "legacy"`. Set `OPTIMIZED_TRAJECTORY_MODE=legacy` before initialization to keep it selected across resets.

From the target repository root in PowerShell:

```powershell
& ./ControlIntegration/Trajectory/OptimizedPlanner/Run-Stage01Verification.ps1 -Stage 2
```

From the source integration repository root in MATLAB:

```matlab
start_performance("tests")
```

For a read-only Simulink update check, run from the target repository root in MATLAB:

```matlab
addpath(fullfile(pwd,'ControlIntegration','Trajectory','OptimizedPlanner'))
verifyStage02ModelUpdate(fullfile(pwd,'evidence','trajectory-integration','stage-02'))
```

## Results

MATLAB R2025b passed **30 integration checks**, **five negative fixture checks** and **five startup checks**. The Stage 1 recheck passed all **10 robot** and **19 handover** checks. The shared source suite passed all **eight default groups**, including the original metric and demonstration tests.

| Feasible recorded fixture | Planning knots | Worst Hermite orientation error at taught anchors | Worst planning FK position residual |
| --- | ---: | ---: | ---: |
| Line | 29 | 5.215 µrad | 1.277 µm |
| Arc | 27 | 7.304 µrad | 1.277 µm |
| Full circle | 61 | 6.890 µrad | 1.277 µm |
| Multi-segment | 69 | 5.234 µrad | 1.277 µm |

All four MATLAB-facing references matched the standalone optimized planner. The arc and circle reached distinct recorded rotations, with a maximum desired rotation error of 1.07e-14 rad. Circular tangent tests included the full-circle seam. Playback tests covered exact knots, interior samples, off-grid stops, endpoint hold, repeated times, reversal, reset and plan replacement. Invalid rotations, a mismatched initial pose, the archived unreachable and continuity cases, and the archived self-collision fixture all rejected and invalidated the preceding reference. The collision fixture hit 62 sampled poses with the Stage 2 check grid.

The offline validation derives Hermite coefficients temporarily for continuous extrema. Runtime playback retains one coefficient interval. No full electrical simulation ran.

`TrajectoryExecution` is a subsystem diagram and cannot be updated as a standalone model. The read-only update attempt through `FullSystem_Electrical_Testbench` completed initialization and was stopped after approximately eight minutes, when Windows reported resource error `0x800705AF`. The host compile result remains unverified. No model was saved. [Simulink update evidence](evidence/trajectory-integration/stage-02/simulink-update.csv)

[Integration evidence](evidence/trajectory-integration/stage-02/) contains the fixture recordings, numerical summaries and rejection reasons.
