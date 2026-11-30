function params = init_robot_params()
%INIT_ROBOT_PARAMS Shared parameters for the kinematic welding-robot prototype.
% All lengths are in metres and all angles are in radians.
%
% Joint limits and link dimensions below are provisional kinematic values.
% Replace them with the agreed CAD/DH model before reporting physical or
% actuator-level results. No mass or inertia data is defined yet.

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

% Joint limits [deg], one row per joint: [lower upper]. Starting values
% typical of this arm layout; confirm each one in the CAD assembly (rotate
% the joint until something touches, then back off a few degrees) and
% narrow it where the CAD shows less room.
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
% Required margin: datasheet value >= safety_factor * requirement.
params.dynamics.actuator.safety_factor = 1.5;
% Path speed factors checked by check_actuator_sizing (1 = nominal path).
params.dynamics.actuator.speed_factors = [0.5 1 2];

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
params.dynamics.cad.csv_file = fullfile(fileparts(mfilename('fullpath')), ...
    '..', 'CAD', 'mass_properties.csv');
params.dynamics.cad.csv_units = 'si';
% The reference CSV was computed from the STEP B-rep (Open CASCADE), which
% already gives tensor elements. Use 'solidworks' for SolidWorks exports.
params.dynamics.cad.csv_products = 'tensor';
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
params.checks.velocity_map_tol_m_s = 1e-3;
% Warn when the path comes this close to a singular configuration.
params.checks.min_sigma_warn = 0.02;
end
