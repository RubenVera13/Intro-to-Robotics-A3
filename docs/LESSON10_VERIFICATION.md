# Integrated design and verification (Lesson 10)

This document shows how the project follows the Lesson 10 evidence chain:

> task → requirement set **R** → design variables **x_d** → models → performance → verification

Each arrow is backed by a model, a test or a measurement in this repository. One command, `run('run_all.m')`, produces every number below. The results go to `results/lesson10/`.

> **Status of the numbers.** The values in this document come from a GNU Octave replica run of 13 Dec 2026. That run used the committed MATLAB reference motion (`results/joint_motion.csv`, 7 Dec run) and the SolidWorks rev. C mass data. They are **provisional** until the clean-checkout `run_all.m` in MATLAB R2026b rewrites `results/lesson10/`. If the two differ, use the MATLAB files.

## 1. Task and requirement set R

The task is to trace the plus, circle and star seams on a flat plate (0.30 × 0.45 m, top face at z = 0.25 m), with the torch tilted 15°. The robot must stay inside the joint limits confirmed in the CAD, avoid the workpiece, the table and itself, and carry a 2.25 kg tool package. The model covers kinematics and dynamics only: there is no arc and no deposition.

`matlab/project_requirements.m` turns this task into 16 measurable requirements. Every threshold is read from `init_robot_params.m`, so the requirement list and the checks in the code always agree.

| ID | Category | Requirement | Metric | Threshold |
|---|---|---|---|---|
| R1 | Kinematics | Joint trajectory reproduces the weld path | max TCP position / orientation error | ≤ 0.50 mm, ≤ 1.0° |
| R2 | Kinematics | Joints stay inside the CAD-confirmed limits | joints closer than the margin to a limit | none (margin 2°) |
| R3 | Kinematics | No IK branch switch | max joint step per 10 ms sample | ≤ 3° |
| R4 | Workspace | Task region inside the workspace, away from full stretch | path reach ratio; share of the plate grid reached with the torch axis | ≤ 0.90; 100 % |
| R5 | Dexterity | Well-conditioned Jacobian on the path and over the task region | σ_min of the 6×7 J | ≥ 0.020 |
| R6 | Model validity | Own Newton–Euler/Lagrange models equal the toolbox | max difference | ≤ 1e-8 N·m |
| R7 | Model validity | Simscape equals MATLAB inverse dynamics | torque difference; TCP deviation | ≤ max(0.05 N·m, 1 %); ≤ 1 mm |
| R8 | Dynamic feasibility | Actuators carry the nominal 2.25 kg tool | smallest peak/RMS/speed margin | ≥ 1.5 |
| R9 | Dynamic feasibility | Margins hold with a 3.25 kg tool | smallest margin | ≥ 1.5 |
| R10 | Dynamic feasibility | Margins hold with the real 0.45 m tool | smallest margin | ≥ 1.5 |
| R11 | Safety | Clearance along the path | arm / torch / self | ≥ 10 / 2 / 0 mm |
| R12 | Control | Closed-loop TCP tracking, nominal and adverse cases | worst RMS / peak TCP error | ≤ 0.50 / 1.00 mm |
| R13 | Control | Recovery from a 20 N step force (snagged hose) | time to stay within 0.1 mm | ≤ 0.5 s |
| R14 | Control | No actuator saturation (including ×2 speed) | share of control steps clipped | 0 % |
| R15 | Design | Rev. C lengths inside the feasible set F | rev. C ∈ F | yes |
| R16 | Reproducibility | All test suites pass from one command | suites passed | all |

## 2. Design variables x_d and the design-dependent model

The design variables are:

- **Geometry:** link offsets (waist height 0.30 m, upper arm 0.35 m, forearm 0.35 m), the spherical-wrist layout, and the tool offset (0.15 m).
- **Joint limits** (CAD).
- **Actuators:** FHA-C model for each joint.
- **Tool package:** mass and length.
- **Controller gains:** ω_n.

Each one enters the model through `init_robot_params.m`. The forward map f_xd : Q → SE(3) (`forward_kinematics_tip.m`, `dh_forward_kinematics.m`), the Jacobian, M(q), V and G, and the closed loop all depend on x_d. `design_study.m` changes the upper-arm and forearm lengths and rebuilds every model for each candidate.

The feasible set is

F = { x_d : g_i(x_d) ≤ 0 },

with the constraints

- g1: the path is solvable inside the joint limits, without a branch switch;
- g2: reach ratio ≤ 0.90;
- g3: σ_min ≥ 0.02;
- g4: peak, RMS and speed margins ≥ 1.5.

The objective is the utilisation of the most loaded actuator:

Φ(x_d) = max_j max( peak|τ_j| / τ_max,j , rms(τ_j) / τ_cont,j )

The peak is taken over the speed factors ×0.5, ×1 and ×2, and the RMS on the nominal path. Lower Φ is better: Φ = 1/1.5 is the edge of the sizing rule.

## 3. Evidence per Lesson 10 script

### 3.1 Workspace (script 3), `workspace_analysis.m`

- **W = f(Q):** 20 000 joint vectors are drawn uniformly inside the joint limits and passed through the forward kinematics. The resulting point cloud is plotted against the plate and the weld path in `fig_workspace.png`.
- **Numerical coverage:** the plate top face and the clearance plane (z + 50 mm) are gridded at 20 mm (736 points). Each grid point is solved by damped least squares (`dls_ik_pose.m`) with the welding torch axis, with the joint limits enforced. The result: **100 % of the 736 points are reached**. The smallest σ_min over the grid is 0.128, and every grid solution stays at least 16.8° from all joint limits. The path itself uses at most 76.6 % of the shoulder-to-wrist reach.

### 3.2 Jacobian and manipulability (script 4)

- `analyze_jacobian.m` gives the path values: full rank on all 2311 samples, σ_min = 0.179 (at t = 8.20 s), and Yoshikawa w = √det(J Jᵀ).
- For the redundant 6×7 Jacobian, w is computed as the product of the singular values, which the slides recommend instead of wedging all columns together.
- The task-grid map of σ_min is the third panel of `fig_workspace.png`.

### 3.3 Dynamic feasibility (script 5)

- `torque_analysis.m` and `check_actuator_sizing.m` cover the speed factors ×0.5/×1/×2 and the tool cases 0.80/2.25/3.25 kg plus the 0.45 m rod.
- The independent model checks are the own Newton–Euler, Lagrange and Simscape implementations (R6, R7).
- The torque results are in `results/week3/SUMMARY.txt`.

### 3.4 Controller and simulation evidence (slide 10), `closed_loop_sim.m`

The Simscape model is driven by the motion and returns torques (inverse dynamics). The closed-loop study works the other way round: the controller computes the torque and the simulated motion is the result (forward dynamics).

**Controller:** computed torque with integral action, on the nominal rigid-body model plus the reflected rotor inertia J_r:

τ = (M̂(q_m) + J_r)(q̈_ref + K_d ė + K_p e + K_i ∫e) + ĥ(q_m, q̇_est)

- The torque is clipped at each actuator's maximum torque.
- The integral is frozen on a saturated joint (anti-windup).
- Control and integration run at 1 kHz.
- q̇_est is a backward difference of the measured angle, filtered at 50 Hz.
- The gains place a triple pole at −ω_n: K_p = 3ω_n², K_d = 3ω_n, K_i = ω_n³.

**Plant:** (M(q) + J_r) q̈ = τ + J_vᵀ F_ext − h(q, q̇), integrated with semi-implicit Euler. `arm_dynamics_terms.m` provides M and h. The tests check it against `rne_torques.m` and `mass_matrix_lagrange.m` to within 1e-10.

| Case | What is adverse | RMS / peak TCP error [mm] | Settle [s] | Saturated | Peak power [W] |
|---|---|---|---|---|---|
| nominal | none | 0.012 / 0.033 | – | 0 % | 47 |
| payload_error | robot carries 3.25 kg, controller assumes 2.25 kg | 0.010 / 0.101 | – | 0 % | 54 |
| disturbance | 20 N lateral step force on the TCP, 10.0–11.0 s (circle weld) | 0.044 / 0.620 | 0.13 (on), 0.13 (off) | 0 % | 47 |
| sensor_noise | joint-angle noise σ = 2e-5 rad (17-bit encoder) | 0.013 / 0.040 | – | 0 % | 61 |
| combined_x2 | payload error + force + noise at twice the path speed | 0.079 / 0.630 | 0.12 (on), 0.14 (off) | 0 % | 142 |
| saturation_stress (not a requirement) | actuators limited to 80 % of their nominal peak torque | 509 / 1124 | – | 97 % of steps | 293 |

The stress case shows why the sizing margin matters. With 80 % of the nominal peak torque, the shoulder and elbow can no longer hold the arm against gravity. The torque stays clipped and the TCP leaves the seam by tens of centimetres. With the datasheet limits (margin ≥ 2.65 on the shoulder), no requirement case saturates.

### 3.5 Verification matrix (script 6)

- `verification_matrix.m` closes every requirement with a value and PASS/FAIL.
- The output is `results/lesson10/verification_matrix.csv` and `verification_matrix.md`, ready to paste into the report.
- In this replica the expected result is: R1–R9 and R11–R15 PASS; R10 FAIL, accepted as a stated limitation; R7 and R16 are filled in by the MATLAB `run_all.m`.
- R10 is the real-length tool case: margin 1.49 against the 1.5 rule at J4–J6. It was accepted on 3 Dec 2026, with FHA-14C on J4–J6 named as the redesign.
- `run_all.m` counts the pipeline as passed only if every other requirement passes.

## 4. The design loop (slide 12)

### 4.1 Iterations that happened

| Iteration | Change to x_d | Evidence | Constraint that drove the next step |
|---|---|---|---|
| Rev. A (reference CAD, 29 Nov) | first concept, 6061 structure, point-mass motors, 1.0 kg torch | 30.12 kg moving mass (4.5 kg counted twice in overlaps). Replica shoulder 65.6 / 47.2 N·m, elbow 30.0 / 26.1 N·m | **Infeasible:** solids interpenetrate, J5/J6 collide from 20°, elbow clear only to about 138° (< 150° limit) |
| Rev. B (29 Nov) | disjoint Y slabs at shoulder and elbow, gimbal wrist, J6 limit ±60° | 23.26 kg; every joint clear to its limit; replica shoulder 43.7 / 31.2 N·m | Actuators were still point masses, so the sizing evidence was incomplete |
| Rev. C (29 Nov – 7 Dec) | FHA-C actuators as bodies, 2.25 kg tool package, **J3 upgraded to FHA-25C-50 with brake**, J5 −40…120° | SolidWorks rebuild 15/15 parts PASS, 14/14 interference poses PASS, 25.73 kg; MATLAB shoulder 51.21 / 36.17 N·m | All requirements pass except R10 (accepted limitation) |
| Controller (13 Dec) | ω_n = 25 → **50 rad/s** | At 25 rad/s the 20 N step gave a 2.55 mm peak TCP error (R12 FAIL). At 40 rad/s it gave 0.98 mm, too close to the limit. At 50 rad/s it passes with margin, and the noise case improves as well | R12 |

Data sources: `CAD/VALIDATION_2026-11-29.md`, `CAD/GEOMETRY_CHANGES_revB.md`, `CAD/GEOMETRY_CHANGES_revC.md`, `CAD/VALIDATION_SOLIDWORKS_revC.md`, `results/week3/SUMMARY.txt`. The rev. A and rev. B torques come from replica runs and are only used here to compare the revisions.

### 4.2 Arm-length sweep, `design_study.m`

- **Swept values:** upper arm and forearm lengths, each 0.30–0.40 m in 25 mm steps (25 designs).
- **Mass model:** the CAD links 2 and 3 are stretched along their axes, and their structural mass changes in proportion to the length (first order). Actuators and the tool are unchanged.
- **Not re-checked:** collision clearance for the swept designs.

Results (25 of 25 designs feasible, Octave replica, path stride 2):

| Upper arm \ forearm [m] | 0.300 | 0.325 | 0.350 | 0.375 | 0.400 |
|---|---|---|---|---|---|
| 0.300 | 0.487 | 0.508 | 0.556 | 0.607 | 0.661 |
| 0.325 | 0.502 | **0.486 (best)** | 0.533 | 0.584 | 0.638 |
| 0.350 | 0.519 | 0.503 | **0.506 (rev. C)** | 0.557 | 0.611 |
| 0.375 | 0.539 | 0.523 | 0.505 | 0.527 | 0.581 |
| 0.400 | 0.562 | 0.545 | 0.527 | 0.507 | 0.549 |

Values are Φ. The binding term of Φ is the RMS torque margin; the peak margin is ≥ 2.3 everywhere. The reach ratio rises from 0.67 (0.40/0.40 m) to 0.89 (0.30/0.30 m), right at the 0.90 limit, and σ_min falls from 0.224 to 0.108 in the same direction. Full table: `results/lesson10/design_study.csv`, map: `fig_design_study.png`.

**Reading the result:** rev. C lies inside F (R15 passes), with Φ = 0.506, so its most loaded actuator uses about half its rating. The best feasible design, 0.325/0.325 m, lowers Φ by only 4 % (0.486). It also moves the path closer to full stretch (reach ratio 0.82 against 0.77) and lowers σ_min from 0.179 to 0.147. Φ is nearly flat along the diagonal where the two lengths are equal, because the workpiece position fixes the arm posture. The gain is too small to justify a new CAD revision before the deadline, so rev. C is kept. The sweep supports this choice and shows the direction a rev. D would take: slightly shorter, equal-length links.

## 5. Limitations of this evidence

- The closed loop uses a rigid-body model. Harmonic-drive elasticity, friction and motor current dynamics are not modelled, so ω_n = 50 rad/s (8 Hz) has to stay below the first joint resonance of the real drives.
- The design sweep uses a first-order mass model and does not repeat the collision check.
- The workspace grid checks the torch axis. The roll about the axis is free and joint 7 sets it.
- R10 (real-length tool) is an accepted limitation, as stated in the report.
