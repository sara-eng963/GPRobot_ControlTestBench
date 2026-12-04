# Trajectory integration stage 01

Source `Moallam456/Simulation-ControlGP` is pinned at `638d55aed1c4aa402439ccb33522a2f43865ff72`. The isolated `integration/optimized-trajectory` checkout was based on `sara-eng963/GPRobot_ControlTestBench` remote `main` at `fe4bcb73e1a412f5b231bf930b1f3449eca21557`. The latter matches the audited revision. Work was limited to standalone MATLAB checks and handover helpers.

## Robot compatibility

All ten checks passed in MATLAB R2025b over zero, the target `initialQ = deg2rad([0 0 -120 60 131.25 0])`, and 20 deterministic joint configurations in the common limits. Both imports use the same six revolute joints, order, signed axes, origins and base-to-flange conventions, with a fixed `tcp` child of the flange. Positions use metres and joint angles use radians. The flange-to-TCP transforms agreed exactly. The target URDF, target configuration and source joint ranges agreed at ±π rad. These are provisional software limits.

| Comparison | Largest observed residual | Tolerance |
| --- | ---: | ---: |
| Target vs. source TCP FK position and rotation | 0 m / 0 rad | 1e-10 m / 1e-10 rad |
| Existing target control FK vs. target URDF | 4.58e-16 m / 2.58e-16 rad | 1e-10 m / 1e-10 rad |
| Source vs. target Robotics System Toolbox TCP Jacobian | 0 | 1e-10 per element |
| Existing target control Jacobian vs. source after row permutation | 6.66e-16 | 1e-10 per element |
| Pinned analytical IK and branch adapter, target FK round-trip | 1.287e-6 m / 5.195e-6 rad | 1e-5 m / 1e-4 rad |
| IK solution delta from corresponding joint seed | 8.833e-5 rad | 1e-4 rad |

MATLAB uses angular rows first. The target controller uses linear rows first and matches the MATLAB Jacobian after permutation `[4:6 1:3]`. The Jacobians are expressed in base coordinates. The pinned solver found 4–8 FK- and limit-validated analytical candidates per requested pose, and the seeded continuity adapter accepted all 22. Joint axes and origin transforms used a 1e-12 numerical tolerance. Both imported URDFs reported identical body masses, centres of mass and inertia components. The URDF text also matched after normalizing line endings, including the base inertial block. This is a file and kinematics comparison. Physical inertias, encoder signs and limits, and Simscape dynamic behavior require separate validation.

[Pose residuals](evidence/trajectory-integration/stage-01/pose-residuals.csv) · [Joint and inertial comparison](evidence/trajectory-integration/stage-01/body-comparison.csv) · [Flange-to-TCP matrix](evidence/trajectory-integration/stage-01/flange-to-tcp.csv) · [Tolerances](evidence/trajectory-integration/stage-01/tolerances.json)

## Pinned dependency boundary

The [dependency manifest](ControlIntegration/Trajectory/OptimizedPlanner/dependency-manifest.json) lists source file origins by role. It covers the analytical IK and branch adapter, line and circular primitives, S-curve generation and continuous Cartesian reference, active-interval Hermite and offline coefficient preparation, and taught-input, numerical and provisional velocity checks. The source demonstrations are listed for tracing geometry and orientation behavior.

The checkout uses a read-only external source at the pinned revision. The launcher checks the exact Git SHA and tracked cleanliness. `openStage01Dependencies` adds only the listed source directories inside the verification scope, checks which files MATLAB resolves, and restores the caller's path. The pinned robot loader temporarily resolves its robot-specific files from their own directory. There are no copied planner algorithms and no activation through the testbench startup or block callbacks.

## MATLAB–Simulink handover

The active interface remains `[ok,qStart] = plan_taught_trajectory(type,n,Q,P,R)`. The new standalone helper prepares a request and leaves execution to a future adapter.

| Simulink input | Isolated request |
| --- | --- |
| `type` values 1, 2, 3, 4 | Preserved as `simulinkType` and mapped to `line`, `arc`, `circle`, `multi` |
| `n` | `waypointCount`. Line takes 2, arc and circle take 3, multi takes 3–100 |
| `Q(6,M)` | All recorded `Q(:,1:n).'` as `recordedJoints_rad` (N×6). Row 1 supplies `startJoints_rad` |
| `P(3,M)` | All recorded `P(:,1:n).'` as `points_m` (N×3), in the robot base frame |
| `R(3,3,M)` | All recorded base-to-TCP rotations through page `n`, including intermediate pages |
| Explicit helper inputs | `orientationPolicy="enforce_recorded_waypoints"`, `planningPeriod_s`, and `commandPeriod_s`. Verification uses 0.050 and 0.002 s |

Buffers may have inactive padding. The helper checks dimensions, finiteness, provisional joint limits and proper SO(3) rotations. The first pose must match seed FK within 1e-9 m in position and 1e-8 Frobenius norm in rotation. The helper assumes SI inputs and performs no unit conversion. The inherited full-circle direction is `+1` about the normal defined by the ordered points. Its three poses remain available in the request. The orientation policy expresses the required future behavior and does not authorize dispatch to the pinned planner.

| Path | Current target planner | Pinned optimized source at this revision |
| --- | --- | --- |
| Line | Blends both recorded endpoint rotations | Uses seed orientation and a built-in final ZYX rotation |
| Arc | Path-induced rotation plus twist to reach the recorded final rotation. The middle orientation is unused | Path-induced rotation plus twist towards a seed-relative built-in final rotation. The taught orientation pages are unsupported |
| Full circle | Holds the first recorded rotation through closure. The two additional rotations are unused | Holds the seed rotation through closure with the current orientation sweep of zero |
| Multi-segment | Holds the first recorded rotation through all segments | Holds the seed orientation through all segments |

The pinned `validateTaughtPath` accepts seed, taught positions and optional circle direction. It has no interface for recorded orientation arrays. A later integration must explicitly implement or reject unsupported orientation policies. It must preserve recorded inputs and avoid substituting demonstration orientations.

### Proposed reference

`stage01TrajectoryReference` returns `trajectoryReference.t` as an N×1 time column and `q`, `qd`, `qdd` as 6×N arrays in joint radians, rad/s and rad/s². It transposes internal N×6 joint arrays. The row `edges` preserves the segment accessor's layout. It represents exact segment start and stop times with the final time included. The column `segmentBoundaries_s` and one-based `stopIndices` locate the same retained knots, including any stops off the command grid. Stop velocities are zero. Joint acceleration at a boundary follows the producing evaluator's convention.

The reference also carries the ordered per-segment `profiles` row, with global windows and normalized seven-phase S-curve metadata, and a `poseDesired(4,4,N)` base-to-TCP array. The caller supplies an immutable `planID` and records `validationStatus` as `UNVALIDATED`, `NUMERICAL_PASS`, or `REJECTED`. Packaging does not publish to the MATLAB base workspace or certify physical feasibility. The existing sampled linear playback still owns execution.

## Verification and reproduction

The reproducible run passed all 10 robot checks and all 19 handover checks in MATLAB R2025b. The handover checks covered every path type and intermediate rotation preservation, invalid dimensions and reflected rotations, initial position and orientation consistency, stop boundaries, phase metadata, and the pinned geometry, timing, Hermite and velocity utilities. [Robot checks](evidence/trajectory-integration/stage-01/robot-checks.csv) · [Handover checks](evidence/trajectory-integration/stage-01/handover-checks.csv)

Run from the integration checkout in PowerShell. The default source is the adjacent `Simulation-ControlGP-performance` checkout.

```powershell
& ./ControlIntegration/Trajectory/OptimizedPlanner/Run-Stage01Verification.ps1
```

Override the source path when needed.

```powershell
& ./ControlIntegration/Trajectory/OptimizedPlanner/Run-Stage01Verification.ps1 -SourceRoot 'C:/GradProject/Simulation-ControlGP-performance'
```

The launcher writes compact evidence under `evidence/trajectory-integration/stage-01/` and its full MATLAB log under ignored `outputs/`. No Simulink model is loaded by the verification, and no dynamic simulation or hardware connection is required.

For the next integration stage, settle the recorded orientation policy for each path type, connect only an offline adapter first, and verify its exact stop and endpoint behavior against the existing reference contract. Physical motion review still requires validated actuator limits, collision geometry, and commissioning evidence.
