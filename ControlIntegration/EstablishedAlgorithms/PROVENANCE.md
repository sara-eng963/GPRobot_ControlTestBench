# Established Algorithms

Selected project dependencies packaged locally for portability.

## Admittance and F/T Sensor
- Source: https://github.com/sara-eng963/AdmittanceControl_GP
- Branch: main
- Base commit: 880f265
- Includes local modifications to design_6axis_admittance.m and FT_Sensor_6D.slx.
- Initialization paths adapted for standalone testbench operation.

## Motor Parameters
- Source: https://github.com/Moallam456/Simulation-ControlGP
- Branch: main
- Commit: bc7c417
- Three motor initialization scripts copied unchanged.

## Robot Model
The testbench's packaged URDF remains the authoritative robot model.

## Verification
All 11 local dependencies verified after resetting MATLAB and Simulink.


## Trajectory Planning and Approach
- Source: https://github.com/Moallam456/Simulation-ControlGP
- Branch: main
- Commit: bc7c41780155e4b5f344012148ae4d480573ccbc
- Original geometry, time-scaling, quaternion interpolation,
  joint trajectory generation and ADLS IK functions are preserved.
- Demonstration pipelines adapted into callable position planners.
- Original planning parameters and mathematical calculations retained.
- Testbench-specific FK and Jacobian adapters use the packaged Robot V2 URDF.
- The original 50 ms Cartesian planning interval is retained.
- Position references are interpolated at the 2 ms execution interface.

### Verification and Limitations
- Straight-line, circular-arc and multi-segment planning verified.
- Original quintic joint-space approach generation verified.
- Full-circle planning encountered an ADLS convergence failure.
- Failed plans are rejected without publishing invalid references.
- Interactive straight-line approach and playback demonstrated.
- Final settling timeout observed during integrated execution.
- Motor parameter estimation and dynamic performance validation remain pending.
