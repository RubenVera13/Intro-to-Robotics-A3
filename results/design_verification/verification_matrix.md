| ID | Requirement | Test | Metric | Threshold | Value | Status |
|---|---|---|---|---|---|---|
| R1 | Joint trajectory reproduces the weld path | check_ik_result (IK and exported motion vs. path) | max TCP position / orientation error | <= 0.50 mm, <= 1.0 deg | 0.0122 mm, 0.0000 deg | **PASS** |
| R2 | All joints stay inside the CAD-confirmed limits | check_ik_result (motion vs. params.robot.joint_limits_deg) | joints closer than the margin to a limit | none (margin 2.0 deg) | none (closest 25.8 deg) | **PASS** |
| R3 | No IK branch switch along the path | check_ik_result (largest joint step per sample) | max abs(dq) between samples | <= 3.0 deg | 0.562 deg | **PASS** |
| R4 | Task region inside the workspace, away from full stretch | workspace_analysis (sampled W = f(Q), DLS grid with torch axis) | path reach ratio; share of plate/clearance grid reached | <= 0.90; >= 100 % | 0.766; 100.0 % of 736 points | **PASS** |
| R5 | Well-conditioned Jacobian on the path and the whole task region | course_analysis / analyze_jacobian; workspace_analysis grid | smallest singular value of the 6x7 J | >= 0.020 | path 0.1788, task grid 0.1283 | **PASS** |
| R6 | Own Newton-Euler/Lagrange models equal the toolbox | course_analysis (model identity and frame checks) | max model difference | <= 1e-08 N*m | 21 of 21 course-model checks pass | **PASS** |
| R7 | Simscape inverse dynamics equals MATLAB inverseDynamics | compare_torques | torque difference per joint; TCP deviation | <= max(0.05 N*m, 1 % of peak); <= 1.0 mm | max diff 6.53e-12 N*m, TCP 0.0122 mm | **PASS** |
| R8 | Peak, RMS and speed margins of every actuator | torque_analysis / check_actuator_sizing (speeds x0.5, x1, x2) | smallest datasheet/requirement margin | >= 1.50 | 1.97 (RMS, UpperElbow) | **PASS** |
| R9 | Margins hold with the 3.25 kg tool package | torque_analysis (tool case heavy_3p25kg) | smallest margin | >= 1.50 | 1.68 (RMS, UpperElbow) | **PASS** |
| R10 | Margins hold with the tool as a 0.45 m rod | torque_analysis (tool case long_tool_2p25kg) | smallest margin | >= 1.50 | 1.48 (peak, WristInboard) | **FAIL** |
| R11 | Clearance along the whole path | check_path_collisions | min clearance arm / torch / self | >= 10 / 2 / 0 mm | 35.7 / 2.8 / 48.6 mm | **PASS** |
| R12 | Closed-loop TCP tracking, nominal and adverse cases | closed_loop_sim (cases with requirement = true) | worst RMS / peak TCP error | <= 0.50 / 1.00 mm | 0.0791 / 0.6301 mm (worst: combined_x2) | **PASS** |
| R13 | TCP back on the seam after a 20 N step force starts and ends | closed_loop_sim (cases with a force) | time to stay within 0.10 mm | <= 0.50 s | 0.140 s | **PASS** |
| R14 | No torque saturation in the requirement cases (incl. x2 speed) | closed_loop_sim (datasheet torque limits) | share of control steps clipped | 0 % | 0.00 % | **PASS** |
| R15 | Rev. C lengths inside the feasible set F of the length sweep | design_study (g1..g4 for every x_d) | rev. C in F | yes | 25 of 25 designs feasible; rev. C Phi = 0.506, best Phi = 0.486 at 0.325/0.325 m | **PASS** |
| R16 | All test suites pass from one command | run_all.m | test suites passed | all | 5 of 5 suites | **PASS** |

- R10: Known limitation (decision 2026-12-03): FHA-11C kept at J4-J6; a real-length tool needs FHA-14C there (CAD/ACTUATOR_SELECTION.md section 3).
- R14: Stress case saturation_stress (not a requirement): clipped 97 % of steps, peak TCP error 1002.2 mm.
