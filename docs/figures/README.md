# Report figures

Figures of the final report, kept in the repository so the results can be viewed without running MATLAB. They come from the REPORT-READY run on the SolidWorks rev. C mass data (December 7, 2026).

- The MATLAB figures are produced by `matlab/export_report_figures.m` from the saved results of `run_all.m`. It writes them to `results/report_figures/` (300 dpi PNG plus a vector PDF), which is not tracked; copy the PNG files here when the results change.
- Figures 2 to 4 are SolidWorks screenshots of `robot_revC.SLDASM`; Figure 10 is a Mechanics Explorer screenshot of `simulink/welding_robot.slx`.

| Figure | File | Content |
|---|---|---|
| 1 | [fig01_kinematic_chain_dh.png](fig01_kinematic_chain_dh.png) | Kinematic chain with DH frames {0}…{T} and d1, a2, d4, dT, in the zero pose and a weld pose |
| 2 | [fig02_zero_pose.png](fig02_zero_pose.png) | SolidWorks assembly, zero pose (arm straight up) |
| 3 | [fig03_weld_pose.png](fig03_weld_pose.png) | SolidWorks assembly, weld pose |
| 4 | [fig04_interference_J3_150.png](fig04_interference_J3_150.png) | SolidWorks Interference Detection at J3 = 150°: link3_elbow vs. actuator_J3, no interference (3.5 mm clearance) |
| 5 | [fig05_tcp_path.png](fig05_tcp_path.png) | Commanded TCP path over the workpiece |
| 6 | [fig06_joint_angles.png](fig06_joint_angles.png) | Joint angles and range used vs. limits |
| 7 | [fig07_joint_rates.png](fig07_joint_rates.png) | Joint velocities and accelerations |
| 8 | [fig08_jacobian_measures.png](fig08_jacobian_measures.png) | Jacobian measures along the path |
| 9 | [fig09_simscape_block_diagram.png](fig09_simscape_block_diagram.png) | Generated Simscape block diagram |
| 10 | [fig10_mechanics_explorer_t18p83.png](fig10_mechanics_explorer_t18p83.png) | Simscape Mechanics Explorer frame at t = 18.83 s, during the star |
| 11 | [fig11_joint_torques.png](fig11_joint_torques.png) | Joint torques: MATLAB, gravity only, Simscape |
| 12 | [fig12_torque_split.png](fig12_torque_split.png) | Torque split M q̈ + V vs. G, shapes shaded |
| 13 | [fig13_speed_sensitivity.png](fig13_speed_sensitivity.png) | Sensitivity to path speed (×0.5, ×1, ×2) |
| 14a | [fig14a_tool_sensitivity.png](fig14a_tool_sensitivity.png) | Sensitivity to the tool package |
| 14b | [fig14b_shape_utilisation.png](fig14b_shape_utilisation.png) | Actuator utilisation per shape |
