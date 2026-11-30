# 7-DOF Welding-Path Robot Simulation

**Course:** Introduction to Robotics, NTUST, Fall 2026 (final project)  
**Team:** Emmanuel Acosta, Ivan Arce, Mauricio Olmedo, Rafael Pereira, Ruben Vera

## Project goal

Build a seven-axis robot model, trace plus, circle, and star paths above a flat workpiece, and use Simscape Multibody inverse dynamics to estimate the required joint torques.

This is an academic robot simulation. The current model represents the torch path and rigid-body kinematics; it does not simulate an arc, heat transfer, weld deposition, or a specific commercial robot.

## Current status

The full pipeline runs end to end:

1. **Path and IK.** It generates the three paths, checks that they are within reach, solves inverse kinematics, and verifies the result (solver status, pose error, joint limits, configuration jumps). It then exports smoothed joint position, velocity, and acceleration.
2. **MATLAB dynamics.** `inverseDynamics` gives the joint torques, split into the total and the gravity-only part.
3. **Course-model checks** (`course_analysis.m`). The model is re-derived the way the course does it, and every result is compared with the toolbox: a modified Denavit–Hartenberg table (Ch. 3), the geometric Jacobian with singularity and manipulability measures along the path (Ch. 5), gravity torques by τ = Jᵀ F (Ch. 5), an own iterative Newton–Euler routine (Ch. 6), and the split τ = M(q)q̈ + V(q, q̇) + G(q), with M and V also derived from the Lagrangian (Ch. 6). See "Course-model checks" below.
4. **Simscape dynamics.** A Simscape Multibody model, generated from the same parameters, is driven by the same motion. Its torques are checked against MATLAB's: they currently agree to about 1e-11 N·m on every joint.

**Still missing:** the CAD geometry and real mass properties. The torques currently come from **placeholder** link masses (13.6 kg in total), so they are not report results yet. See `CAD/README.md` for how to enter the CAD values, and `simulink/README.md` for the Simscape model.

The kinematic model uses seven single-axis revolute joints:

| Axis | Joint | Local axis |
|---:|---|---|
| 1 | Waist | Z |
| 2 | Shoulder | Y |
| 3 | Upper elbow | Y |
| 4 | Arm twist | Z |
| 5 | Wrist inboard | Y |
| 6 | Wrist outboard | X |
| 7 | Tool interface roll | Z |

### Modified DH table (Craig convention)

`params.robot.dh_table` in `init_robot_params.m` is derived from the joint offsets, so the offsets stay the single source of truth. Every zᵢ points along the positive joint axis, so θᵢ = qᵢ + offset. Frame 0 is the base frame, and the tool frame is Trans(z, 0.15 m) from frame 7.

| i | a(i−1) [m] | α(i−1) | d(i) [m] | θ(i) |
|---:|---:|---:|---:|---|
| 1 | 0 | 0 | 0.30 | q1 |
| 2 | 0 | −90° | 0 | q2 − 90° |
| 3 | 0.35 | 0 | 0 | q3 + 90° |
| 4 | 0 | +90° | 0.35 | q4 |
| 5 | 0 | −90° | 0 | q5 − 90° |
| 6 | 0 | −90° | 0 | q6 − 90° |
| 7 | 0 | −90° | 0 | q7 − 90° |

`tests/run_model_tests.m` checks that this table gives the same tip pose as the chain in `forward_kinematics_tip.m`. If the CAD changes the joint layout (an offset off the link Z axis), `dh_table` is left empty and the table must be re-derived.

The torch tip is a fixed frame 0.15 m beyond the seventh joint. The link dimensions are provisional values, not CAD measurements. The joint limits (`params.robot.joint_limits_deg`) are starting values typical of this layout, still to be confirmed against the CAD assembly. The workpiece sits at x = 0.45 m, so the path uses at most about 77% of the arm's reach. The wrist joints are modeled as individual revolute axes, not Simscape Universal Joint blocks.

## Run the simulation

### Requirements

- MATLAB R2024a or later (tested with R2026b)
- Robotics System Toolbox
- Simulink, Simscape, and Simscape Multibody for the Simscape stage. Without them the script still runs the IK and MATLAB torques and skips Simscape.

From the repository root, run:

```matlab
run('matlab/run_simulation.m')
```

The script leaves a `project_result` structure in the MATLAB workspace. It contains the robot, path, joint positions, smoothed `q`/`qd`/`qdd`, Simulink-ready time series (`joint_motion_ts`), per-sample IK statuses, and position/orientation error measurements. It prints a pass/fail verification table (`ik_report`). It also leaves `torques` (MATLAB), `sim_result` (Simscape), and `dynamics_report` (the comparison) in the workspace. Results are saved to `results/joint_motion.*` and `results/joint_torques.*`. The script opens plots of the path, joint angles, velocities, accelerations, and joint torques.

Tests:

```matlab
run('tests/run_core_tests.m')      % core MATLAB only
run('tests/run_dynamics_tests.m')  % mass properties + hand-calculated torques
run('tests/run_model_tests.m')     % DH, Jacobian, Newton-Euler, Lagrange (core MATLAB)
```

## Course-model checks

`run_simulation.m` calls `course_analysis.m` after the MATLAB torques. It prints a pass/fail table, draws two figures (Jacobian measures along the path, and the M q̈ / V / G torque split per joint), and saves `results/course_analysis.mat`, `results/course_analysis_checks.csv` and `results/torque_terms_peak.csv`.

| Chapter | What is checked | Functions |
|---|---|---|
| 3 | DH forward kinematics = chain forward kinematics | `dh_forward_kinematics.m`, `forward_kinematics_tip.m` |
| 5 | Jacobian rank, smallest singular value, Yoshikawa manipulability w = √det(J Jᵀ), elbow stretch (q3 → 0 is a boundary singularity), J4–J7 wrist alignment, velocity map v = J_v q̇ | `geometric_jacobian.m`, `analyze_jacobian.m` |
| 5 | Gravity torque τ_g = −Σ J_ciᵀ (mᵢ g) = `gravityTorque` | `gravity_torque_jacobian.m` |
| 6 | Iterative Newton–Euler (Craig eqs. 6.45–6.53) = `inverseDynamics` | `rne_torques.m` |
| 6 | τ = M q̈ + V + G adds up; M symmetric and positive definite; M from the kinetic energy (Lagrange) = Newton–Euler M = `massMatrix` | `decompose_joint_torques.m`, `mass_matrix_lagrange.m` |
| 6 | V from the Christoffel symbols of M = Newton–Euler V (test only) | `velocity_terms_lagrange.m` |

The thresholds are in `params.checks` (`model_identity_tol_*`, `velocity_map_tol_m_s`, `min_sigma_warn`). The torque values in these plots are only as good as the mass properties; the identities hold for any mass data.

## Model and parameter files

- `matlab/init_robot_params.m` — shared kinematic, workpiece, path, and IK parameters.
- `matlab/build_welding_robot.m` — creates the seven-revolute `rigidBodyTree` from those parameters.
- `matlab/generate_welding_ik.m` — generates the path, solves IK, records per-sample errors, and plots results.
- `matlab/run_simulation.m` — project entry point; runs IK, verification, MATLAB and Simscape dynamics, and saves results.
- `matlab/import_cad_mass_properties.m` — reads and checks `CAD/mass_properties.csv` (SolidWorks export) for `source = 'cad'`.
- `matlab/link_mass_properties.m` — per-link mass, CoM, and inertia (placeholder parts, or CAD values).
- `matlab/compute_joint_torques.m` — joint torques from `inverseDynamics` (total and gravity-only).
- `matlab/build_simscape_model.m` — generates `simulink/welding_robot.slx` from the parameters.
- `matlab/run_simscape_dynamics.m` — simulates the Simscape model with the exported motion.
- `matlab/compare_torques.m` — pass/fail comparison of Simscape and MATLAB torques.
- `matlab/check_path_reachability.m` — geometric reach test run before IK.
- `matlab/compute_joint_derivatives.m` — smooths IK output and computes `qd`, `qdd`.
- `matlab/forward_kinematics_tip.m` — toolbox-free forward kinematics, used as an independent check.
- `matlab/check_ik_result.m` — pass/fail checks against `params.checks`.
- `matlab/dh_forward_kinematics.m`, `link_kinematics.m`, `geometric_jacobian.m`, `analyze_jacobian.m` — DH kinematics, link poses, Jacobian and singularity measures.
- `matlab/rne_torques.m`, `mass_matrix_lagrange.m`, `velocity_terms_lagrange.m`, `gravity_torque_jacobian.m`, `decompose_joint_torques.m` — Newton–Euler, Lagrange and static-force formulations.
- `matlab/course_analysis.m` — runs all of the above on the path and compares with the toolbox.
- `tests/run_model_tests.m` — tests of the course-model functions (core MATLAB only).
- `tests/run_core_tests.m` — tests for the geometric helpers (core MATLAB only).
- `tests/run_dynamics_tests.m` — tests of mass properties and hand-calculated torques.

All lengths use metres, angles use radians, and time uses seconds. Before making physical torque claims, replace provisional dimensions and joint bounds with the agreed CAD model and add mass, center-of-mass, and inertia data for each link.

## Verification still needed

- Confirm the seven-axis definition and frame conventions against the team CAD/DH model.
- Confirm the joint limits in the CAD assembly and re-run the IK checks (`check_ik_result.m`). With the starting limits, the elbow is the tightest joint: up to 124° of its 150° limit.
- Add robot and torch collision geometry before claiming link-level collision avoidance; the current lift only raises the TCP above the workpiece plane.
- Replace the placeholder mass properties with CAD values (`CAD/README.md`), then re-run and confirm `compare_torques` still passes.
- Record the MATLAB release and toolbox versions used for the final reproducibility run.

## Team roles

- **Member 1** — Mechanical design, CAD, and URDF/model parameters
- **Member 2** — Simscape assembly and environment
- **Member 3** — Trajectory generation and inverse kinematics
- **Member 4** — Inverse dynamics and torque analysis
- **Member 5** — Verification, visualization, and documentation

## References

- Course material: *Introduction to Robotics (M4609301)* — Week 01 Handout
- MathWorks: [Computing Actuator Torques Using Inverse Dynamics](https://www.mathworks.com/help/sm/ug/computing-actuator-torques-using-inverse-dynamics.html)
- Carbone, G., & Laribi, M. A. (Eds.). *Robot Design: From Theory to Service Applications*. Springer.
