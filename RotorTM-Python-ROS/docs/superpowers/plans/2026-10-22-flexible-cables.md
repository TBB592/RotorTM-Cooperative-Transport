# Flexible Cables Implementation Plan

**Goal:** physically coupled massive elastic tensile cables with repeatable three-UAV experiments.
**Architecture:** pure numerical core, ROS adapter, configuration and existing launch integration. Preserve the ideal engine.
**Tech Stack:** NumPy, ROS Noetic, RK4, existing RotorTM controllers and RViz.

- [ ] Create tests/test_flexible_cables.py. Check compressed-element zero tension, known elastic force, mass partition, internal force balance, gravity and timestep convergence. Run before implementation and observe failure.
- [ ] Create rotor_tm_sim/src/rotor_tm_sim/flexible_cables.py. Expose segment_forces(points, velocities, rest_lengths, axial_rigidity, viscosity), CableParameters and FlexibleTransport(state, derivative, step, diagnostics). Run numerical tests after implementation.
- [ ] Create flexible_simulation.py. Preserve /payload/odom, /dragonflyN/odom, /system/marker and /payload/path. Read existing FM commands; publish /rope/endpoint_tensions, /rope/max_strain, /rope/slack_segments. Publish rope vertices directly from integrated state.
- [ ] Add configurable cable parameters under rotor_tm_config/config/rope_params/flexible_cables.yaml. Mark all example material values explicitly.
- [ ] Extend runsim.py and editable_launch.launch with rope_model and rope_params arguments. Default to flexible; ideal remains selectable. Back up files before mutation; synchronize the Linux runtime and desktop copy.
- [ ] Validate hover, complete circular transport and a short load disturbance. Save metrics separately from the ideal baseline. Do not claim the original paper numbers still apply.
- [ ] Add a nonblocking process lock and clean output directories to the experiment runner. Repeated runs return to the initial hover; full reset uses existing launch lifecycle. Document limits and repeat instructions.
