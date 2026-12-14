function params = init_robot_params()
%INIT_ROBOT_PARAMS Shared parameters for the kinematic welding-robot prototype.
% All lengths are in metres and all angles are in radians.
%
% Joint limits and link dimensions below are provisional kinematic values.
% Replace them with the agreed CAD/DH model before reporting physical or
% actuator-level results. Mass data: params.dynamics (CAD rev. C CSV).

params.model.data_format = 'row';

params.robot.joint_labels = {'Waist', 'Shoulder', 'UpperElbow', ...
    'ArmTwist', 'WristInboard', 'WristOutboard', 'ToolInterface'};
params.robot.body_names = {'link1_waist', 'link2_shoulder', ...
    'link3_elbow', 'link4_twist', 'link5_wrist_in', ...
    'link6_wrist_out', 'link7_tool'};
params.robot.joint_names = {'j1_waist', 'j2_shoulder', ...
    'j3_upper_elbow', 'j4_arm_twist', 'j5_wrist_inboard', ...
    'j6_wrist_outboard', 'j7_tool_interface'};
params.robot.parent_names = {'base', 'link1_waist', 'link2_shoulder', ...
    'link3_elbow', 'link4_twist', 'link5_wrist_in', 'link6_wrist_out'};

% Seven independently actuated revolute axes: Z-Y-Y-Z-Y-X-Z.
params.robot.joint_axes = [
    0 0 1
    0 1 0
    0 1 0
    0 0 1
    0 1 0
    1 0 0
    0 0 1];

% Transform from each parent body to its joint frame, expressed as xyz [m].
params.robot.joint_origins_xyz_m = [
    0 0 0.30
    0 0 0.00
    0 0 0.35
    0 0 0.35
    0 0 0.00
    0 0 0.00
    0 0 0.00];
params.robot.weld_tip_offset_xyz_m = [0 0 0.15];

% Modified Denavit-Hartenberg table (Craig, Ch. 3), derived from the joint
% offsets above so that they stay the single source of truth. One row per
% joint: [a_(i-1) [m], alpha_(i-1) [rad], d_i [m], theta_offset_i [rad]],
% with theta_i = q_i + theta_offset_i. Every z_i points along the positive
% model joint axis. Frame 0 is the base frame; the tool frame is
% Trans(z, weld_tip_offset) from frame 7. dh_forward_kinematics.m uses it,
% and tests/run_core_tests.m checks it against forward_kinematics_tip.m.
% The derivation assumes the Z-Y-Y-Z-Y-X-Z layout with every offset along
% the link's Z axis; if the CAD changes that, dh_table is left empty and
% the DH table must be re-derived by hand.
o = params.robot.joint_origins_xyz_m;
dh_layout_ok = isequal(params.robot.joint_axes, ...
        [0 0 1; 0 1 0; 0 1 0; 0 0 1; 0 1 0; 1 0 0; 0 0 1]) && ...
    all(all(o(:, 1:2) == 0)) && o(2, 3) == 0 && all(o(6:7, 3) == 0) && ...
    all(params.robot.weld_tip_offset_xyz_m(1:2) == 0);
if dh_layout_ok
    params.robot.dh_table = [
        0        0        o(1,3)           0
        0       -pi/2     0               -pi/2
        o(3,3)   0        0                pi/2
        0        pi/2     o(4,3)+o(5,3)    0
        0       -pi/2     0               -pi/2
        0       -pi/2     0               -pi/2
        0       -pi/2     0               -pi/2];
else
    params.robot.dh_table = [];
end
params.robot.dh_tool_d_m = params.robot.weld_tip_offset_xyz_m(3);
clear o dh_layout_ok

% Joint limits [deg], one row per joint: [lower upper]. Confirmed by
% single-joint sweeps without interference in the reference CAD rev. C and
% in the SolidWorks assembly (CAD/VALIDATION_SOLIDWORKS_revC.md). Coupled
% limits are listed in CAD/GEOMETRY_CHANGES_revC.md.
params.robot.joint_limits_deg = [
    -170  170    % Waist
     -90  110    % Shoulder
     -10  150    % Upper elbow (bends one way only)
    -180  180    % Arm twist
     -40  120    % Wrist inboard (rev. C: J6 actuator meets link4 at ~-43 deg)
     -60   60    % Wrist outboard (rev. B CAD: link 7 meets link 5 at ~66 deg)
    -180  180];  % Tool interface roll
params.robot.joint_limits_rad = deg2rad(params.robot.joint_limits_deg);
params.robot.joint_limits_status = ...
    ['single-joint sweeps clear in reference CAD rev. C (2026-11-29); ' ...
    'coupled limits in CAD/GEOMETRY_CHANGES_revC.md'];
params.robot.inertial_properties_status = ...
    ['reference CAD rev. C (CAD/step/revC, 2026-11-29): conceptual ' ...
    'structure + modelled FHA-C actuator bodies + 2.25 kg tool package ' ...
    '(CAD/GEOMETRY_CHANGES_revC.md); confirm with a MATLAB run'];

% Mass properties. Until CAD values exist, link_mass_properties.m builds
% each link from simple placeholder parts so the dynamics pipeline runs:
%   * an aluminium tube from the link's joint to the next joint, or a short
%     hub tube where that distance is (near) zero;
%   * a point-like motor mass at the link's own joint;
%   * on link 7, the welding torch as a solid cylinder up to the tip.
% These numbers are NOT measurements. Torques computed from them show that
% the pipeline works; they are not results for the report.
% 'cad' = CAD/mass_properties.csv: conceptual reference geometry (6061-T6)
% plus the selected actuators as modelled bodies and a 2.25 kg tool package
% (CAD/GEOMETRY_CHANGES_revC.md). motor_mass_kg and torch_mass_kg below are
% used only by the 'placeholder' builder.
params.dynamics.source = 'cad';           % 'placeholder' or 'cad'
params.dynamics.density_kg_m3 = 2700;     % aluminium
params.dynamics.link_outer_radius_m = [0.060 0.055 0.050 0.045 0.040 ...
    0.035 0.030];
params.dynamics.wall_thickness_m = 0.005;
params.dynamics.hub_length_m = 0.08;
params.dynamics.motor_mass_kg = [2.0 2.0 1.5 1.0 0.8 0.6 0.4];
params.dynamics.torch_mass_kg = 1.0;
params.dynamics.torch_radius_m = 0.02;

% Selected actuators (CAD/ACTUATOR_SELECTION.md), one entry per joint.
% Torques and speeds are OUTPUT-side datasheet values (after the gear).
% The masses themselves are in CAD/mass_properties.csv (rows actuator_Jk,
% on link k-1, since the housing of actuator k is bolted to link k-1);
% the J1 actuator sits on the fixed base. rotor_inertia_out is the motor +
% wave-generator inertia reflected to the output (datasheet GD^2/4). The
% rigidBodyTree and the Simscape model do not contain it, so
% check_actuator_sizing.m adds rotor_inertia_out .* qdd to the link torques.
params.dynamics.actuator.model = {'FHA-17C-50-US250', ...
    'FHA-25C-100-US250 (brake)', 'FHA-25C-50-US250 (brake)', ...
    'FHA-11C-100', 'FHA-11C-100', 'FHA-11C-100', 'FHA-8C-100'};
params.dynamics.actuator.mass_kg = [2.5 4.8 4.8 0.62 0.62 0.62 0.40];
params.dynamics.actuator.max_torque_N_m = [39 230 150 11 11 11 4.8];
% Continuous torque: FHA-C 'Continuous torque' (typical, on heatsink),
% FHA-C mini 'Continuous torque'.
params.dynamics.actuator.cont_torque_N_m = [15 75 35 4.2 4.2 4.2 2.0];
params.dynamics.actuator.max_speed_rpm = [96 45 90 60 60 60 60];
params.dynamics.actuator.rotor_inertia_out_kg_m2 = ...
    [0.17 4.1 1.0 0.067 0.067 0.067 0.029];
% Gear ratio N of each harmonic drive (the number after the frame size in
% the model name). Actuator space (Craig Sec. 3.6): motor angle
% theta_m = N .* q, motor speed = N .* qd; see actuator_space.m.
params.dynamics.actuator.gear_ratio = [50 100 50 100 100 100 100];
% Required margin: datasheet value >= safety_factor * requirement.
params.dynamics.actuator.safety_factor = 1.5;
% Path speed factors checked by check_actuator_sizing and torque_analysis
% (1 = nominal path; 2 = the same path in half the time).
params.dynamics.actuator.speed_factors = [0.5 1 2];

% Torque and sizing analysis (torque_analysis.m): tool-package cases for the
% torch-mass sensitivity. Each case replaces the 'torch' row of the CAD
% CSV on link 7 (set_tool_payload.m). com_z_m = [] keeps the CSV CoM;
% rod_length_m = [] scales the CSV inertia with the mass (same geometry),
% otherwise the tool is a uniform rod of that length starting at the
% flange. The model TCP stays 0.15 m beyond J7 in every case (decision of
% 2026-11-29); only the mass data change.
params.analysis.torch_cases = struct( ...
    'name', {'neck_only_0p80kg', 'nominal_2p25kg', 'heavy_3p25kg', ...
        'long_tool_2p25kg'}, ...
    'description', { ...
        'GX-R 400G neck only (original selection, no sensor/flange)', ...
        'Tool package in the CSV: neck + X-R Sensor T1 + flange', ...
        'Tool package + 1.0 kg allowance for hose drag / spatter shield', ...
        'Real tool length bound: 2.25 kg as a 0.45 m uniform rod'}, ...
    'mass_kg', {0.80, 2.25, 3.25, 2.25}, ...
    'com_z_m', {[], [], [], 0.105 + 0.45/2}, ...
    'rod_length_m', {[], [], [], 0.45});
params.analysis.nominal_torch_case = 'nominal_2p25kg';

% CAD values (Member 1). When source = 'cad', these replace the placeholder
% parts. Units: kg, m, kg*m^2. Express them in each link frame; give the
% inertia about the link's center of mass as [Ixx Iyy Izz Iyz Ixz Ixy]
% (tensor elements). One row per link, link 7 including the torch.
params.dynamics.cad.mass_kg = [];
params.dynamics.cad.com_m = [];
params.dynamics.cad.inertia_com_kg_m2 = [];
% Preferred route: leave the three arrays above empty and keep the CAD
% values in csv_file (one row per component, see CAD/SOLIDWORKS_GUIDE.md).
% With source = 'cad', import_cad_mass_properties.m reads and checks the
% file and fills the arrays. csv_units: 'si' (kg, m) or 'mmgs' (g, mm).
% csv_products: 'solidworks' (products copied as SolidWorks prints them,
% signs flipped on import) or 'tensor' (already -integral of xy dm).
% Since 2026-12-07 the SolidWorks rev. C export is used
% (CAD/mass_properties_solidworks_revC.csv, CAD/macros/RebuildRevC.bas). It
% matches the Open CASCADE reference CSV within 0.001 % in mass and inertia
% and 0.003 mm in CoM (CAD/VALIDATION_SOLIDWORKS_revC.md). The reference
% CSV CAD/mass_properties.csv stays as the cross-check (csv_products =
% 'tensor').
params.dynamics.cad.csv_file = fullfile(fileparts(mfilename('fullpath')), ...
    '..', 'CAD', 'mass_properties_solidworks_revC.csv');
params.dynamics.cad.csv_units = 'si';
% SolidWorks prints +integral(xy dm); the importer flips the sign once.
% Use 'tensor' for the Open CASCADE reference CSV.
params.dynamics.cad.csv_products = 'solidworks';
if strcmpi(params.dynamics.source, 'cad') && ...
        isempty(params.dynamics.cad.mass_kg)
    cad = import_cad_mass_properties(params.dynamics.cad.csv_file, ...
        params.robot.body_names, ...
        'Units', params.dynamics.cad.csv_units, ...
        'Products', params.dynamics.cad.csv_products);
    params.dynamics.cad.mass_kg = cad.mass_kg;
    params.dynamics.cad.com_m = cad.com_m;
    params.dynamics.cad.inertia_com_kg_m2 = cad.inertia_com_kg_m2;
    params.dynamics.cad.components = cad.components;
end
% Status of the mass data, printed on every torque and sizing result. Set report_ready
% to true only when the CSV holds the SolidWorks rev. C mass properties (or
% they have been checked to match this reference CSV) AND run_all.m passes
% in MATLAB. Until then torques are labelled PROVISIONAL.
params.dynamics.cad.revision = ['C, SolidWorks rebuild 2026-12-07 ' ...
    '(15/15 parts and 14/14 interference poses PASS)'];
params.dynamics.cad.report_ready = true;

% Simscape inverse dynamics. Torques from Simscape and from MATLAB's
% inverseDynamics must agree within this tolerance (per joint).
params.simscape.model_name = 'welding_robot';
params.simscape.enabled = true;
params.checks.torque_match_abs_N_m = 0.05;
params.checks.torque_match_rel = 0.01;   % fraction of that joint's peak
params.checks.simscape_tcp_error_m = 1e-3;

params.environment.gravity_m_s2 = [0 0 -9.81];
% x = 0.45 m keeps the path within about 78% of the shoulder-to-wrist reach
% (it needed about 92% at x = 0.55 m, close to full stretch).
params.environment.workpiece_center_m = [0.45 0.00 0.25];
% Workpiece plate [x y z] size [m]. Its top face is at workpiece_center_m(3)
% (the TCP runs on that face), so the plate fills z = 0.23 .. 0.25 m. It
% covers the three shapes (x 0.315 .. 0.555, y -0.185 .. 0.195) with margin.
params.environment.workpiece_size_m = [0.30 0.45 0.02];
% Station frame {S} (Craig Sec. 3.8): origin at the centre of the plate's
% top face, axes parallel to the base frame {B}, so B_S T = Trans(center).
% Every commanded weld pose is a goal frame {G} given relative to {S};
% where_is_tool.m evaluates S_T T = inv(B_S T) * B_W T * W_T T (eq. 3.18).
params.environment.T_base_station = ...
    [eye(3), params.environment.workpiece_center_m(:); 0 0 0 1];
% Table under the plate, [xmin xmax ymin ymax zmin zmax] [m]. ASSUMED
% fixture (not in the CAD): a 0.6 x 0.8 m bench from the floor (z = 0, the
% robot base plane) up to the plate's underside.
params.environment.table_box_m = [0.25 0.85 -0.40 0.40 0.00 0.23];

% Collision geometry for check_path_collisions.m, from the reference CAD
% rev. C dimensions (CAD/GEOMETRY_CHANGES_revC.md, build_reference_cad.py).
% One row per solid: {name, link index, p0 [m], p1 [m], r0 [m], r1 [m]}.
% Each solid is a cylinder or cone frustum from p0 (radius r0) to p1
% (radius r1), in the frame of the link that carries it (origin at that
% link's joint, aligned with the base frame in the zero pose). Boxes are
% replaced by their circumscribed cylinders, so every solid contains the
% CAD part (conservative). Link 0 is the fixed base. The torch nozzle (the
% last 5 mm, z 0.145 .. 0.150 in the link 7 frame) touches the weld by
% definition and is not listed. Keep this table in step with the CAD.
params.collision.primitives = {
    % name               link  p0                    p1                  r0      r1
    'link1_turntable'      1  [0 0 -0.238]          [0 0 -0.220]        0.088   0.088
    'link1_column'         1  [0 0 -0.220]          [0 0 -0.090]        0.060   0.060
    'link1_pedestal'       1  [0 0.055 -0.220]      [0 0.055 -0.078]    0.071   0.071
    'actuator_J2'          1  [0 0.000 0]           [0 0.110 0]         0.088   0.088
    'link2_boss'           2  [0 -0.127 0]          [0 -0.005 0]        0.048   0.048
    'link2_tube'           2  [0 -0.085 0]          [0 -0.085 0.350]    0.042   0.042
    'actuator_J3'          2  [0 -0.1535 0.350]     [0 -0.0435 0.350]   0.086   0.086
    'link3_hub'            3  [0 -0.040 0]          [0 0.040 0]         0.046   0.046
    'link3_tube'           3  [0 0 0]               [0 0 0.235]         0.038   0.038
    'link3_flange'         3  [0 0 0.235]           [0 0 0.250]         0.048   0.048
    'link4_ring_bridge'    4  [0 -0.088 -0.0865]    [0 0.088 -0.0865]   0.042   0.042
    'link4_fork_neg'       4  [0 -0.081 -0.0865]    [0 -0.081 0.016]    0.022   0.022
    'link4_fork_pos'       4  [0 0.081 -0.0865]     [0 0.081 0.016]     0.022   0.022
    'link4_J5_bracket'     4  [0 0.098 -0.030]      [0 0.098 0]         0.023   0.023
    'actuator_J5'          4  [0 0.108 0]           [0 0.173 0]         0.030   0.030
    'link5_ring'           5  [0 0 -0.008]          [0 0 0.008]         0.060   0.060
    'link5_stubs'          5  [0 -0.072 0]          [0 0.072 0]         0.010   0.010
    'actuator_J6'          5  [-0.126 0 0]          [-0.061 0 0]        0.030   0.030
    'link6_housing'        6  [0 0 -0.030]          [0 0 0.030]         0.032   0.032
    'link6_stubs'          6  [-0.043 0 0]          [0.043 0 0]         0.010   0.010
    'link7_shaft'          7  [0 0 0.032]           [0 0 0.095]         0.010   0.010
    'link7_flange'         7  [0 0 0.095]           [0 0 0.105]         0.030   0.030
    'torch_body'           7  [0 0 0.105]           [0 0 0.128]         0.016   0.016
    'torch_cone'           7  [0 0 0.128]           [0 0 0.145]         0.016   0.008};
% Link pairs that are never checked against each other: neighbours share a
% joint, and the gimbal wrist (links 4..7 around the wrist center) was
% shown collision-free by construction and by the CAD sweeps
% (GEOMETRY_CHANGES_revC.md); its cylinder envelopes overlap by design.
params.collision.skip_link_pairs = [0 1; 1 2; 2 3; 3 4; 4 5; 5 6; 6 7; ...
    4 6; 4 7; 5 7];
% Required clearance [m] along the path.
params.checks.min_clearance_workpiece_m = 0.010;  % arm, actuators, flange
params.checks.min_clearance_torch_m = 0.002;      % torch body and cone
params.checks.min_clearance_self_m = 0.0;         % envelope screen

params.trajectory.sample_time_s = 0.01;
params.trajectory.clearance_m = 0.05;
params.trajectory.plus_center_offset_xy_m = [-0.08 -0.14];
params.trajectory.circle_center_offset_xy_m = [0.06 0.00];
params.trajectory.star_center_offset_xy_m = [-0.08 0.14];
params.trajectory.plus_half_length_m = 0.045;
params.trajectory.circle_radius_m = 0.045;
params.trajectory.star_outer_radius_m = 0.055;
params.trajectory.star_inner_ratio = 0.382;
params.trajectory.circle_duration_s = 3.5;
params.trajectory.stroke_duration_s = 1.5;
params.trajectory.lift_duration_s = 0.8;
params.trajectory.transit_duration_s = 1.2;
params.trajectory.star_edge_duration_s = 0.7;

params.ik.torch_tilt_rad = deg2rad(15);
% inverseKinematics order: orientation-error components, then xyz position.
params.ik.weights = [0.1 0.5 0.5 1.0 1.0 1.0];
params.ik.initial_guess_rad = [0.0 -0.35 0.85 0.0 0.75 0.0 0.0];
% Random restarts can jump to a different arm configuration mid-path, which
% shows up as torque spikes later. Keep them off for sequential tracking.
params.ik.allow_random_restart = false;
params.ik.max_iterations = 1500;
params.ik.solution_tolerance = 1e-6;   % MATLAB default
% Closed-form (Pieper) IK used by course_analysis.m for the Ch. 4 checks
% (analyze_inverse_kinematics.m): the q4 self-motion is swept on every
% n-th path sample in steps of q4_step_deg, and the swept solutions are
% fed back through the FK on every pose_check_every_n_q4-th grid point.
params.ik.closed_form.every_n_samples = 20;
params.ik.closed_form.q4_step_deg = 1;
params.ik.closed_form.pose_check_every_n_q4 = 30;

% Joint-motion export for Simscape (q, qd, qdd). The window is in samples;
% set it to 1 to disable smoothing and differentiate the raw IK output.
params.motion.smoothing_method = 'sgolay';
params.motion.smoothing_window_samples = 9;

% Pass/fail thresholds used by check_ik_result.m.
params.checks.max_position_error_m = 0.5e-3;
params.checks.max_orientation_error_rad = deg2rad(1.0);
params.checks.joint_limit_margin_rad = deg2rad(2.0);
% A larger step between consecutive samples (dt = sample_time_s) usually
% means the IK switched configuration branch.
params.checks.max_joint_step_rad = deg2rad(3.0);

% Thresholds used by course_analysis.m. Two implementations of the same
% model must agree to round-off; the velocity mapping v = J*qd is compared
% with a central difference of the tip position, which has an O(dt^2)
% error of its own.
params.checks.model_identity_tol_m = 1e-9;
params.checks.model_identity_tol_N_m = 1e-8;
params.checks.model_identity_tol_rad = 1e-9;
params.checks.velocity_map_tol_m_s = 1e-3;
% Warn when the path comes this close to a singular configuration.
params.checks.min_sigma_warn = 0.02;
% Closed-form IK on the commanded goals vs. the numerical IK path (Ch. 4):
% the difference is the numerical solver and smoothing error, which a
% 0.012 mm TCP error keeps far below this.
params.checks.closed_form_ik_joint_tol_rad = deg2rad(0.1);

%% Design verification (course Lesson 10): requirements, controller, workspace and design loop
% Requirement thresholds that are new with the integrated-design stage
% (design_verification_analysis.m, verification_matrix.m). The other requirements
% reuse the thresholds above; project_requirements.m lists them all.
% Path reach: wrist center at most this fraction of the shoulder-to-wrist
% reach (keeps the elbow away from the stretched-arm singularity).
params.checks.max_reach_ratio = 0.90;
% Task region (plate top and clearance plane) reachable with the torch
% orientation: required fraction of grid points.
params.checks.min_task_coverage = 1.0;
% Closed-loop TCP tracking (whole path, every requirement case).
params.checks.control_rms_tcp_error_m = 0.5e-3;
params.checks.control_peak_tcp_error_m = 1.0e-3;
% Disturbance rejection: TCP error back inside settle_band_m within this
% time after the step force starts and after it ends.
params.checks.control_settle_time_s = 0.5;

% Closed-loop simulation (closed_loop_sim.m): computed-torque (inverse
% dynamics) control with integral action on the rigid-body model plus the
% reflected rotor inertia. Error dynamics per joint
%   e''' + 3 wn e'' + 3 wn^2 e' + wn^3 e = 0  (triple pole at -wn),
% so Kd = 3 wn, Kp = 3 wn^2, Ki = wn^3 act on e = q_ref - q_measured.
params.control.dt_s = 1e-3;                 % controller and integrator step
params.control.wn_rad_s = 50;            % chosen by the design loop, see docs/DESIGN_VERIFICATION.md
params.control.velocity_filter_hz = 50;     % first-order filter on d(q)/dt
params.control.random_seed = 13;            % sensor noise is reproducible
params.control.settle_band_m = 0.1e-3;      % TCP band for settling time
params.control.store_every = 10;            % keep every 10th step (10 ms)
% Adverse cases (course Lesson 10, slide 10). Fields:
%   speed_factor       path time scaling (2 = same path in half the time)
%   plant_torch_case   tool package of the simulated robot (name in
%                      params.analysis.torch_cases); the controller always
%                      uses the nominal one, so a different plant tool is
%                      a payload model error
%   force_N, force_window_s   step force on the TCP [N], base frame, and
%                      its start/end on the nominal time axis [s] (the
%                      circle weld runs from 9.0 to 12.5 s)
%   noise_std_rad      Gaussian joint-angle measurement noise; 2e-5 rad is
%                      about the quantisation of a 17-bit output encoder
%   limit_mode         'datasheet' clips at actuator max torque;
%                      'fraction_of_peak' clips at limit_fraction times the
%                      joint's nominal peak torque (a deliberately
%                      undersized actuator, to show what saturation does)
%   requirement        true: the case is part of requirement R10-R12
params.control.cases = struct( ...
    'name', {'nominal', 'payload_error', 'disturbance', 'sensor_noise', ...
        'combined_x2', 'saturation_stress'}, ...
    'description', { ...
        'Exact model, exact sensors, datasheet torque limits', ...
        'Robot carries the 3.25 kg tool, controller assumes 2.25 kg', ...
        '20 N lateral step force on the TCP during the circle weld', ...
        'Joint-angle noise 2e-5 rad (17-bit encoder), filtered velocity', ...
        'Payload error + force + noise at twice the path speed', ...
        'Actuators limited to 80 % of their nominal peak torque'}, ...
    'speed_factor', {1, 1, 1, 1, 2, 1}, ...
    'plant_torch_case', {'nominal_2p25kg', 'heavy_3p25kg', ...
        'nominal_2p25kg', 'nominal_2p25kg', 'heavy_3p25kg', ...
        'nominal_2p25kg'}, ...
    'force_N', {[0 0 0], [0 0 0], [0 20 0], [0 0 0], [0 20 0], [0 0 0]}, ...
    'force_window_s', {[], [], [10.0 11.0], [], [10.0 11.0], []}, ...
    'noise_std_rad', {0, 0, 0, 2e-5, 2e-5, 0}, ...
    'limit_mode', {'datasheet', 'datasheet', 'datasheet', 'datasheet', ...
        'datasheet', 'fraction_of_peak'}, ...
    'limit_fraction', {1, 1, 1, 1, 1, 0.8}, ...
    'requirement', {true, true, true, true, true, false});

% Workspace evidence (workspace_analysis.m): W = f(Q) by uniform sampling
% of the joint box, and a grid over the task region (plate top face and
% the clearance plane) solved by damped least squares (dls_ik_pose.m) with
% the welding torch axis.
params.workspace.num_samples = 20000;
params.workspace.random_seed = 7;
params.workspace.grid_step_m = 0.02;

% Design loop (design_study.m). Design variables x_d swept around rev. C:
% upper arm (J3 offset) and forearm (J4 offset) lengths. Mass data are
% stretched from the CAD links at constant mass (CoM and second moments
% along the link axis scale with the length); actuators and the tool are
% unchanged. path_stride evaluates every n-th path sample.
params.design.upper_arm_m = 0.30:0.025:0.40;
params.design.forearm_m = 0.30:0.025:0.40;
params.design.path_stride = 2;
end
