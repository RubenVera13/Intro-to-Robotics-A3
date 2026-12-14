# 7-DOF Welding-Path Robot Simulation

**Course:** Introduction to Robotics, NTUST, Fall 2026 (final project)  
**Team:** Emmanuel Acosta, Ivan Arce, Mauricio Olmedo, Rafael Pereira, Ruben Vera

## Project goal

Build a seven-axis robot model, trace plus, circle, and star paths above a flat workpiece, and use Simscape Multibody inverse dynamics to estimate the required joint torques.

This is an academic robot simulation. The current model represents the torch path and rigid-body kinematics; it does not simulate an arc, heat transfer, weld deposition, or a specific commercial robot.

<p align="center">
  <img src="docs/figures/fig03_weld_pose.png" alt="SolidWorks assembly of CAD revision C in a weld pose" height="420">
  &nbsp;&nbsp;
  <img src="docs/figures/fig05_tcp_path.png" alt="Commanded TCP path: plus, circle and star over the workpiece" height="300">
</p>

*Left: SolidWorks assembly of CAD revision C in a pose taken from the weld path. Right: the plus, circle and star paths traced by the torch tip over the workpiece. More figures are in [Results at a glance](#results-at-a-glance) and [`docs/figures/`](docs/figures/README.md).*

**Simulation video:** Mechanics Explorer animation of the plus, circle and star weld paths (Simscape Multibody, CAD rev. C): [release v1.0-video](https://github.com/RubenVera13/Intro-to-Robotics-A3/releases/tag/v1.0-video) ([robot_motion.mp4](https://github.com/RubenVera13/Intro-to-Robotics-A3/releases/download/v1.0-video/robot_motion.mp4), 4.5 MB).

## Repository layout

```text
run_all.m            One command: environment record, all tests, pipeline, torque sizing and design verification
matlab/              Parameters (init_robot_params.m), kinematics, IK, dynamics, analysis
simulink/            Generated Simscape Multibody model (welding_robot.slx) and its notes
tests/               Five test scripts (core, dynamics, course model, torque sizing, design verification)
docs/figures/        Report figures (SolidWorks screenshots and MATLAB exports)
docs/DESIGN_VERIFICATION.md  Requirement set, verification matrix, controller, workspace, design loop
CAD/                 CAD documentation, mass-property CSV files, SolidWorks macros
  step/revC/         Current CAD revision (per-link and assembly STEP files)
  step/, step/revB/  Earlier revisions, kept for traceability
  reference_model/   Python scripts that build and check the reference CAD, and renders
results/             Output of run_all.m: figures, CSV/TXT summaries and logs are committed; .mat files stay local
```

## Current status

The full pipeline runs end to end:

1. **Path and IK.** It generates the three paths, checks that they are within reach, solves inverse kinematics, and verifies the result (solver status, pose error, joint limits, configuration jumps). It then exports smoothed joint position, velocity, and acceleration.
2. **MATLAB dynamics.** `inverseDynamics` gives the joint torques, split into the total and the gravity-only part.
3. **Course-model checks** (`course_analysis.m`). The model is re-derived the way the course does it, and every result is compared with the toolbox: a modified Denavit–Hartenberg table (Ch. 3), a closed-form inverse kinematics by Pieper's method with its solution branches and the arm's redundancy (Ch. 4), the geometric Jacobian with singularity and manipulability measures along the path (Ch. 5), gravity torques by τ = Jᵀ F (Ch. 5), an own iterative Newton–Euler routine (Ch. 6), and the split τ = M(q)q̈ + V(q, q̇) + G(q), with M and V also derived from the Lagrangian (Ch. 6). See "Course-model checks" below.
4. **Simscape dynamics.** A Simscape Multibody model, generated from the same parameters, is driven by the same motion. Its torques are checked against MATLAB's: they currently agree to about 1e-11 N·m on every joint.

5. **Torque and sizing analysis** (`torque_analysis.m`, `check_path_collisions.m`, `write_torque_sizing_results.m`). Torque statistics on the CAD mass data, the gravity vs. motion split, a breakdown per shape, path-speed and tool-package sensitivity, a motor-sizing table against the selected FHA-C actuators, and collision clearance along the path. See "Torque and sizing analysis" below.
6. **Integrated design and verification** (course Lesson 10 evidence chain: `design_verification_analysis.m`, `verification_matrix.m`). A requirement set R1–R16, workspace evidence W = f(Q) with task-region coverage, closed-loop computed-torque control with adverse cases (payload error, step force, sensor noise, ×2 speed, saturation), an arm-length design study with feasible set and objective, and a verification matrix requirement → test → metric → PASS/FAIL. See "Integrated design and verification" below and [`docs/DESIGN_VERIFICATION.md`](docs/DESIGN_VERIFICATION.md).

**Mass data:** `params.dynamics.source = 'cad'` reads `CAD/mass_properties_solidworks_revC.csv`, the SolidWorks rebuild of CAD rev. C (conceptual structure, FHA-C actuator bodies, 2.25 kg tool package; 25.73 kg moving mass). It matches the Open CASCADE reference `CAD/mass_properties.csv` (see `CAD/VALIDATION_SOLIDWORKS_revC.md`), so `params.dynamics.cad.report_ready = true` and results are labelled **REPORT-READY**. See `CAD/README.md` for how to enter the CAD values, and `simulink/README.md` for the Simscape model.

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

![Kinematic chain with DH frames and link dimensions](docs/figures/fig01_kinematic_chain_dh.png)

`tests/run_model_tests.m` checks that this table gives the same tip pose as the chain in `forward_kinematics_tip.m`. If the CAD changes the joint layout (an offset off the link Z axis), `dh_table` is left empty and the table must be re-derived.

### Frame assignment and standard frames (Craig Sec. 3.4, 3.8, 3.9)

The link frames follow Craig's attachment procedure. Each ẑᵢ lies on joint axis i. Each x̂ᵢ lies along the common normal from axis i to axis i+1, or, where the two axes intersect, normal to the plane that contains them. The origins lie on the joint axes.

| Frame | Origin | x̂ᵢ direction (zero pose) | Reason |
|---|---|---|---|
| {0} = {B} | base plate, on the waist axis | base +X | fixed frame; placed on the plate, so d₁ = 0.30 m (Craig's {0} ≡ {1} choice would give d₁ = 0 and B_0 T = Trans(z, 0.30 m)) |
| {1} | waist axis, 0.30 m up | base +X | ẑ₁ and ẑ₂ intersect; x̂₁ is normal to their plane, sign chosen so that {1} = {0} at q₁ = 0 apart from d₁ |
| {2} | shoulder axis, same point | base +Z | ẑ₂ ∥ ẑ₃; x̂₂ lies on their common normal, the upper arm, so a₂ = 0.35 m |
| {3} | elbow axis, 0.65 m up | base +X | ẑ₃ and ẑ₄ intersect at the elbow; x̂₃ is normal to their plane, so the forearm is a pure offset d₄ = 0.35 m |
| {4}–{7} | wrist centre W, 1.00 m up | +X, +Z, +Y, +X | ẑ₄…ẑ₇ meet at W; each x̂ᵢ is normal to the plane of ẑᵢ and ẑᵢ₊₁, so a₄ = a₅ = a₆ = 0 and d₅ = d₆ = d₇ = 0 |
| {T} | torch tip | as {7} | W_T T = Trans(z, 0.15 m) |

The standard frames are {B} = {0}, {W} = {7} (the wrist centre), {T} (the torch tip), the station frame {S} at the centre of the plate's top face (`params.environment.T_base_station`, B_S T = Trans(0.45, 0, 0.25 m)), and one goal frame {G} for each commanded path sample. `where_is_tool.m` evaluates the WHERE equation

S_T T = (B_S T)⁻¹ · B_W T · W_T T,

and `course_analysis.m` compares it with S_G T along the whole path. It also checks that the TCP height above the plate is zero on every weld sample. Closing the DH product over joints 1–4 gives the wrist-centre position in closed form:

p_W = [cos q₁ (a₂ sin q₂ + d₄ sin(q₂+q₃)), sin q₁ (a₂ sin q₂ + d₄ sin(q₂+q₃)), d₁ + a₂ cos q₂ + d₄ cos(q₂+q₃)].

The actuator space (Craig Sec. 3.6) is the joint space scaled by each harmonic drive's gear ratio, θ_m = N q, with N = 50, 100, 50, 100, 100, 100, 100 (`params.dynamics.actuator.gear_ratio`, `actuator_space.m`).

### Inverse kinematics in closed form (Ch. 4)

The path IK is solved numerically (`inverseKinematics`, Levenberg–Marquardt), and `closed_form_ik.m` solves the same problem analytically as a check. The arm meets Pieper's condition (Craig Sec. 4.6): the axes of J5, J6 and J7 intersect at the wrist centre W, and the J4 axis also passes through W. The position of W therefore depends on q₁–q₃ only, so position and orientation decouple:

1. **Wrist centre.** p_W = p_T − d_tool ẑ_T. Then q₁ = atan2(p_Wy, p_Wx) (or + π), and c₃ = (|p_W − d₁ ẑ|² − a₂² − d₄²) / (2 a₂ d₄), q₃ = ± acos c₃, q₂ = atan2(ρ, z) − atan2(d₄ sin q₃, a₂ + d₄ cos q₃). A solution exists only when |c₃| ≤ 1 (Craig Sec. 4.2).
2. **Wrist orientation.** R₄₇ = R_z(q₄)ᵀ R₀₃ᵀ R_T = R_y(q₅) R_x(q₆) R_z(q₇), a Y–X–Z Euler set with q₆ = atan2(−r₂₃, ±√(r₂₁² + r₂₂²)). The wrist singularity is cos q₆ = 0 (J5 and J7 aligned).
3. **Redundancy.** Four wrist axes give three orientation DOF, so one angle is free (Craig Sec. 4.4, n > 6). The free angle is q₄, the arm twist, and it parametrises the self-motion. The null vector of the 6×7 Jacobian has zero J1–J3 components, so the self-motion stays in the wrist and does not move the elbow.

For each q₄ there are 2 × 2 × 2 = 8 solutions (waist front/back, elbow ±, wrist ±). `analyze_inverse_kinematics.m` feeds the closed form with q₄ from the numerical path and checks that it reproduces the path joints and that all eight branches reach the pose. It also records which branch the path uses and sweeps q₄ to find the self-motion range inside the joint limits. On the rev. C path, only one branch is inside the joint limits (waist front, elbow +, wrist +), and the path never leaves it. q₄ could move by at least ±129° without leaving the limits. So the numerical solver's choice of q₄ (between −3° and 14°) is one point on a wide self-motion interval, and the IK weights `params.ik.weights` are what select it.

The torch tip is a fixed frame 0.15 m beyond the seventh joint. The link lengths are the kinematic values that CAD revisions B and C were built on. The joint limits (`params.robot.joint_limits_deg`: waist ±170°, shoulder −90…110°, elbow −10…150°, twist ±180°, wrist inboard −40…120°, wrist outboard ±60°, tool roll ±180°) were confirmed by single-joint sweeps without interference, both in the reference CAD and in the SolidWorks assembly (`CAD/VALIDATION_SOLIDWORKS_revC.md`). The workpiece sits at x = 0.45 m, so the path uses at most about 77% of the arm's reach. The wrist joints are modeled as individual revolute axes, not Simscape Universal Joint blocks.

## Run the simulation

### Requirements

- MATLAB R2024a or later (tested with R2026b)
- Robotics System Toolbox
- Simulink, Simscape, and Simscape Multibody for the Simscape stage. Without them the script still runs the IK and MATLAB torques and skips Simscape.
- Mechanics Explorer (the Simscape animation) needs a Java runtime. On the team's Windows machine with R2026b it opened only after a Java runtime (Amazon Corretto) was installed. The torque pipeline itself does not need it.

From the repository root, run everything (environment record, all tests, pipeline, Torque and sizing analysis) with one command:

```matlab
run('run_all.m')
```

It writes `results/environment.txt` (MATLAB and toolbox versions, git commit, mass-data status), `results/run_all_log.txt` (the console output) and ends with one PASS/FAIL line per stage. To run only the pipeline:

```matlab
run('matlab/run_simulation.m')
```

The script leaves a `project_result` structure in the MATLAB workspace. It contains the robot, path, joint positions, smoothed `q`/`qd`/`qdd`, Simulink-ready time series (`joint_motion_ts`), per-sample IK statuses, and position/orientation error measurements. It prints a pass/fail verification table (`ik_report`). It also leaves `torques` (MATLAB), `sim_result` (Simscape), and `dynamics_report` (the comparison) in the workspace. Results are saved to `results/joint_motion.*` and `results/joint_torques.*`. The script opens plots of the path, joint angles, velocities, accelerations, and joint torques.

Report figures: after `run_all.m`, export every MATLAB and Simulink figure of the report (300 dpi PNG plus vector PDF, numbered as in the report) to `results/report_figures/`, without re-running the simulation:

```matlab
addpath('matlab'); export_report_figures
```

`results/report_figures/INDEX.txt` maps each file to its figure number. The SolidWorks renders and the Mechanics Explorer frame are screenshots and are not produced by the script.

Tests:

```matlab
run('tests/run_core_tests.m')      % core MATLAB only
run('tests/run_dynamics_tests.m')  % mass properties + hand-calculated torques
run('tests/run_model_tests.m')     % DH, Jacobian, Newton-Euler, Lagrange (core MATLAB)
run('tests/run_torque_sizing_tests.m')  % Torque sizing: tool cases, speed scaling, collisions (core MATLAB)
run('tests/run_design_verification_tests.m')  % Design verification: fast dynamics, closed loop, DLS IK, workspace, design, matrix (core MATLAB)
```

## Results at a glance

All figures come from the REPORT-READY run on the SolidWorks rev. C mass data. The MATLAB figures are written by `matlab/export_report_figures.m`; the full set is listed in [`docs/figures/README.md`](docs/figures/README.md).

| Joint torques: MATLAB, gravity only, Simscape | Torque split: M q̈ + V vs. G |
|---|---|
| ![Joint torques](docs/figures/fig11_joint_torques.png) | ![Torque split](docs/figures/fig12_torque_split.png) |
| **Joint angles vs. limits** | **Jacobian measures along the path** |
| ![Joint angles](docs/figures/fig06_joint_angles.png) | ![Jacobian measures](docs/figures/fig08_jacobian_measures.png) |
| **Sensitivity to path speed** | **Sensitivity to the tool package** |
| ![Speed sensitivity](docs/figures/fig13_speed_sensitivity.png) | ![Tool sensitivity](docs/figures/fig14a_tool_sensitivity.png) |

## Torque and sizing analysis

`run_simulation.m` runs it after the course-model checks and writes `results/torque_sizing/`. All of it is core MATLAB (Newton–Euler, `rne_torques.m`, which `course_analysis.m` checks against `inverseDynamics`).

| Item | How | Output |
|---|---|---|
| Peak / RMS per joint | Nominal path and tool package; link torque (rigid body, = Simscape) and actuator torque (+ reflected rotor inertia) | `torque_summary.csv` |
| Gravity vs. motion | τ = M q̈ + V + G (`decompose_joint_torques.m`); peak of each term and the motion share at each joint's peak | `torque_summary.csv`, `fig_torque_split.png` |
| Per shape | Samples labelled plus / circle / star / air (lift, plunge, transit) in `generate_welding_ik.m` (`segment_label`) | `torque_by_shape.csv`, `fig_shape_utilisation.png` |
| Path speed ×0.5 / ×1 / ×2 | Same path, time scaled: q̇ → s q̇, q̈ → s² q̈, so exactly τ(s) = G + s²(M q̈ + V) | `torque_speed_sensitivity.csv`, `fig_speed_sensitivity.png` |
| Tool package | `params.analysis.torch_cases`: 0.80 kg neck only, 2.25 kg nominal, 3.25 kg (hose allowance), 2.25 kg as a 0.45 m rod (bound for the real tool length); `set_tool_payload.m` swaps the torch row of link 7. The kinematics and the 0.15 m TCP do not change. | `torque_torch_sensitivity.csv`, `fig_torch_sensitivity.png` |
| Motor sizing | Rules of `check_actuator_sizing.m` for every tool case: max(path peak over all speed factors, static worst over the joint space) vs. max torque, nominal RMS vs. continuous torque, peak speed at ×2 vs. max speed, safety factor 1.5 | `motor_sizing.csv` |
| Collisions | Solids of CAD rev. C as cylinders/frusta (`params.collision.primitives`) against the workpiece plate, the assumed table and the floor, plus a self-collision screen between non-adjacent links, on every pose of the path | `collision_clearance.csv`, `collision_checks.csv` |

`SUMMARY.txt` collects the key numbers under a status banner (PLACEHOLDER / PROVISIONAL / REPORT-READY). `run_simulation.m` also checks that the Newton–Euler sizing of the nominal case reproduces `check_actuator_sizing.m` (`inverseDynamics`).

Limitation to state in the report (decision 2026-12-03): with the tool modelled as a uniform 0.45 m rod (`long_tool_2p25kg`), the FHA-11C actuators at J4–J6 reach a margin of 1.49 against the 1.5 rule. The selection is kept; a tool of the real length requires J4–J6 to be checked again (see `CAD/ACTUATOR_SELECTION.md` section 3).

Assumptions to state in the report: the table under the plate (`params.environment.table_box_m`) is not in the CAD; the torch nozzle (last 5 mm) touches the weld by definition and is not checked; the collision solids contain the CAD parts, so the clearances are slightly conservative.

## Integrated design and verification

`run_simulation.m` ends with the design verification stage. It writes `results/design_verification/`:

| File | Content |
|---|---|
| `verification_matrix.csv`, `.md` | Requirement → test → metric → threshold → value → PASS/FAIL for R1–R16 (`project_requirements.m`, `verification_matrix.m`) |
| `controller_cases.csv`, `fig_controller_cases.png` | Closed loop (`closed_loop_sim.m`): computed torque + integral action, ω_n = 50 rad/s, 1 kHz, on the forward dynamics with rotor inertia. Cases: nominal, payload error (3.25 kg robot vs. 2.25 kg model), 20 N step force on the TCP, encoder noise, all combined at ×2 speed, and a saturation stress case. Metrics: RMS/peak TCP error, settling time, saturation, peak torque, peak power, energy |
| `workspace_grid.csv`, `fig_workspace.png` | W = f(Q) from 20 000 joint samples, and the plate top face and clearance plane solved on a 20 mm grid with the torch axis (`workspace_analysis.m`, `dls_ik_pose.m`), with σ_min over the plate |
| `design_study.csv`, `fig_design_study.png` | Upper-arm × forearm sweep 0.30–0.40 m: constraints g1–g4 (IK in limits, reach ratio, σ_min, actuator margins), feasible set F and objective Φ = worst actuator utilisation (`design_study.m`) |
| `SUMMARY.txt` | All of the above in text |

The thresholds are in `params.checks` (`max_reach_ratio`, `min_task_coverage`, `control_*`), the controller and cases in `params.control`, the workspace and sweep settings in `params.workspace` and `params.design`. `run_all.m` adds the test results (R16) and counts the pipeline as passed when every requirement passes, except R10 (real-length tool), which misses the 1.5 margin by 0.02 (1.48 at the inboard wrist) and is accepted as a stated limitation. The full write-up, including the design-loop history (rev. A → B → C, controller gain iteration), is in [`docs/DESIGN_VERIFICATION.md`](docs/DESIGN_VERIFICATION.md).

## Course-model checks

`run_simulation.m` calls `course_analysis.m` after the MATLAB torques. It prints a pass/fail table, draws three figures (closed-form IK: q₄ self-motion range and solution count; Jacobian measures along the path; the M q̈ / V / G torque split per joint), and saves `results/course_analysis.mat`, `results/course_analysis_checks.csv` and `results/torque_terms_peak.csv`.

| Chapter | What is checked | Functions |
|---|---|---|
| 3 | DH forward kinematics = chain forward kinematics | `dh_forward_kinematics.m`, `forward_kinematics_tip.m` |
| 3 | WHERE equation through the station frame {S}: TCP vs. goal frame {G}, TCP height on the plate; actuator-space speeds | `where_is_tool.m`, `actuator_space.m` |
| 4 | Existence (max \|cos q₃\| < 1); closed-form (Pieper) IK = numerical path joints, on the reached and on the commanded poses; all 8 branches and the q₄ self-motion reach the pose; the path stays on one branch; the Jacobian null space lies in the wrist joints | `closed_form_ik.m`, `analyze_inverse_kinematics.m` |
| 5 | Jacobian rank, smallest singular value, Yoshikawa manipulability w = √det(J Jᵀ), elbow stretch (q3 → 0 is a boundary singularity), J4–J7 wrist alignment, velocity map v = J_v q̇ | `geometric_jacobian.m`, `analyze_jacobian.m` |
| 5 | Gravity torque τ_g = −Σ J_ciᵀ (mᵢ g) = `gravityTorque` | `gravity_torque_jacobian.m` |
| 6 | Iterative Newton–Euler (Craig eqs. 6.45–6.53) = `inverseDynamics` | `rne_torques.m` |
| 6 | τ = M q̈ + V + G adds up; M symmetric and positive definite; M from the kinetic energy (Lagrange) = Newton–Euler M = `massMatrix` | `decompose_joint_torques.m`, `mass_matrix_lagrange.m` |
| 6 | V from the Christoffel symbols of M = Newton–Euler V (test only) | `velocity_terms_lagrange.m` |

The thresholds are in `params.checks` (`model_identity_tol_*`, `closed_form_ik_joint_tol_rad`, `velocity_map_tol_m_s`, `min_sigma_warn`), and the q₄ sweep settings in `params.ik.closed_form`. The torque values in these plots are only as good as the mass properties; the identities hold for any mass data.

## Model and parameter files

- `matlab/init_robot_params.m` — shared kinematic, workpiece, path, and IK parameters.
- `matlab/build_welding_robot.m` — creates the seven-revolute `rigidBodyTree` from those parameters.
- `matlab/generate_welding_ik.m` — generates the path, solves IK, records per-sample errors, and plots results.
- `matlab/run_simulation.m` — project entry point; runs IK, verification, MATLAB and Simscape dynamics, and saves results.
- `matlab/import_cad_mass_properties.m` — reads and checks the CAD mass-property CSV (currently `CAD/mass_properties_solidworks_revC.csv`) for `source = 'cad'`.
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
- `matlab/where_is_tool.m`, `actuator_space.m` — standard frames and the WHERE transform equation; joint-to-actuator mapping.
- `matlab/closed_form_ik.m`, `analyze_inverse_kinematics.m` — closed-form (Pieper) inverse kinematics with all solution branches; Ch. 4 checks along the path (existence, branches, redundancy).
- `matlab/rne_torques.m`, `mass_matrix_lagrange.m`, `velocity_terms_lagrange.m`, `gravity_torque_jacobian.m`, `decompose_joint_torques.m` — Newton–Euler, Lagrange and static-force formulations.
- `matlab/course_analysis.m` — runs all of the above on the path and compares with the toolbox.
- `matlab/torque_analysis.m`, `set_tool_payload.m`, `static_gravity_worst.m` — joint-torque statistics, sensitivity studies and motor sizing.
- `matlab/check_path_collisions.m` — clearance of the arm and torch to the workpiece, table and floor, and a self-collision screen.
- `matlab/write_torque_sizing_results.m` — Torque and sizing tables, CSV files, figures and `SUMMARY.txt`.
- `matlab/project_requirements.m`, `verification_matrix.m` — requirement set R1–R16 and the PASS/FAIL verification matrix.
- `matlab/closed_loop_sim.m`, `arm_dynamics_terms.m` — closed-loop computed-torque simulation and the fast M(q), h(q, q̇) it uses.
- `matlab/workspace_analysis.m`, `dls_ik_pose.m` — sampled workspace, task-region coverage and the damped least-squares IK.
- `matlab/design_study.m` — arm-length sweep: feasible set F and objective Φ.
- `matlab/design_verification_analysis.m`, `write_design_verification_results.m` — runs the design verification stage and writes `results/design_verification/`.
- `run_all.m` — one command: environment record, all tests, pipeline.
- `tests/run_torque_sizing_tests.m` — tests of the torque and sizing functions (core MATLAB only).
- `tests/run_design_verification_tests.m` — tests of the design verification functions (core MATLAB only).
- `tests/run_model_tests.m` — tests of the course-model functions (core MATLAB only).
- `tests/run_core_tests.m` — tests for the geometric helpers (core MATLAB only).
- `tests/run_dynamics_tests.m` — tests of mass properties and hand-calculated torques.

All lengths use metres, angles use radians, and time uses seconds.

## Verification status

| Item | Status | Evidence |
|---|---|---|
| Frames and DH table vs. kinematic chain | Done | `tests/run_model_tests.m`, `course_analysis.m` |
| Joint limits confirmed in CAD | Done (single-joint sweeps; coupled limits not used by the path) | `CAD/VALIDATION_SOLIDWORKS_revC.md`, `CAD/GEOMETRY_CHANGES_revC.md` |
| Mass properties from CAD | Done (SolidWorks rev. C, 25.73 kg moving mass, matches the reference CAD) | `CAD/VALIDATION_SOLIDWORKS_revC.md` |
| Simscape vs. MATLAB torques | Done (agreement to about 1e-11 N·m) | `compare_torques.m` |
| Link and torch collisions along the path | Done (primitive solids vs. workpiece, table, floor; self-collision screen) | `check_path_collisions.m` |
| MATLAB and toolbox versions recorded | Written by every `run_all.m` run | `results/environment.txt` |
| Requirement set and verification matrix | Done (R1–R16; R10 accepted limitation) | `results/design_verification/verification_matrix.csv` |
| Closed-loop control under adverse cases | Done (computed torque + integral; payload, force, noise, ×2 speed, saturation) | `closed_loop_sim.m`, `results/design_verification/controller_cases.csv` |
| Workspace coverage of the task region | Done (sampled W = f(Q); plate grid with torch axis) | `workspace_analysis.m` |
| Design loop (feasible set, objective) | Done (rev. A → B → C history; arm-length sweep) | `design_study.m`, `docs/DESIGN_VERIFICATION.md` |
| Final reproducibility run on a clean checkout | To do after the code freeze | `run_all.m` |

## Known limitations

- The model's tool offset is 0.15 m with a 2.25 kg tool package; the real torch is about 0.45 m long. With the tool modelled as a 0.45 m rod, J4–J6 fall just under the 1.5 sizing margin (see "Torque and sizing analysis").
- The table under the workpiece plate is assumed, not part of the CAD; the collision solids are slightly conservative.
- The CAD is conceptual geometry for mass properties and clearances, not a manufacturing design.
- No arc, heat transfer or weld deposition is modelled.
- The closed-loop study uses a rigid-body plant: harmonic-drive elasticity, friction and current dynamics are not modelled, so the 50 rad/s position bandwidth must stay below the first joint resonance of the real drives.
- The arm-length design study uses a first-order mass model (links stretched, structure mass proportional to length) and does not re-check collisions.

## Team roles and contributions

The five members worked in one shared development environment, so every commit was made from a single GitHub account (RubenVera13). The commit history therefore does not show who did which part. The work was divided by assigned role:

| Role | Responsibility | Main files |
|---|---|---|
| **Emmanuel Acosta:** Mechanical design and model parameters | CAD revisions A–C, SolidWorks rebuild and assembly, joint-limit and interference checks, mass properties, actuator selection | `CAD/`, `matlab/init_robot_params.m`, `matlab/import_cad_mass_properties.m`, `matlab/link_mass_properties.m` |
| **Mauricio Olmedo:** Simscape assembly and environment | Generated Simscape Multibody model, frame alignment, simulation inputs and outputs, Mechanics Explorer animation | `matlab/build_simscape_model.m`, `matlab/run_simscape_dynamics.m`, `simulink/` |
| **Rafael Pereira:** Trajectory generation and inverse kinematics | Plus, circle and star weld paths, reach check, sequential IK, smoothing and derivatives, IK pass/fail checks | `matlab/generate_welding_ik.m`, `matlab/check_path_reachability.m`, `matlab/compute_joint_derivatives.m`, `matlab/check_ik_result.m` |
| **Ruben Vera:** Inverse dynamics and torque analysis | MATLAB and own Newton–Euler torques, Lagrange formulation, gravity/motion split, torque sensitivity studies, motor sizing | `matlab/compute_joint_torques.m`, `matlab/rne_torques.m`, `matlab/mass_matrix_lagrange.m`, `matlab/torque_analysis.m`, `matlab/check_actuator_sizing.m` |
| **Ivan Arce:** Verification, visualization and documentation | Simscape vs. MATLAB comparison, DH/Jacobian course checks, collision checks, tests, `run_all.m`, plots, README and report | `matlab/compare_torques.m`, `matlab/course_analysis.m`, `matlab/check_path_collisions.m`, `tests/`, `run_all.m`, documentation |

Changes were integrated through pull requests into `main`, one feature branch per task.

## References

- Course material: *Introduction to Robotics (M4609301)* — Week 01 Handout
- MathWorks: [Computing Actuator Torques Using Inverse Dynamics](https://www.mathworks.com/help/sm/ug/computing-actuator-torques-using-inverse-dynamics.html)
- Carbone, G., & Laribi, M. A. (Eds.). *Robot Design: From Theory to Service Applications*. Springer.

## License

Released under the [MIT License](LICENSE). Copyright (c) 2026 the five team members listed above.
