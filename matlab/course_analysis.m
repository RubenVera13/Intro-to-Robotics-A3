function report = course_analysis(project_result, torques, params)
%COURSE_ANALYSIS Kinematic and dynamic checks that follow course Ch. 3-6.
%   report = COURSE_ANALYSIS(project_result, torques, params) runs, on the
%   exported (smoothed) motion of generate_welding_ik:
%     Ch. 3  DH forward kinematics (dh_forward_kinematics.m) against the
%            rigidBodyTree-style chain (forward_kinematics_tip.m);
%     Ch. 3  standard frames {B},{S},{W},{T},{G} and the WHERE equation
%            S_T T = inv(B_S T) B_W T W_T T (where_is_tool.m): TCP vs goal
%            in the station frame, TCP height on the plate; actuator
%            space theta_m = N q (actuator_space.m);
%     Ch. 4  closed-form inverse kinematics by Pieper's method
%            (closed_form_ik.m, analyze_inverse_kinematics.m): existence
%            (wrist centre inside the reachable shell), the closed form
%            against the numerical IK on the reached and on the commanded
%            poses, all eight solution branches, which branch the path
%            uses, and the redundancy (null space of J, q4 self-motion);
%     Ch. 5  geometric Jacobian along the path: rank, smallest singular
%            value, manipulability, distance to the elbow and wrist
%            singularities, and the velocity mapping v = J*qd
%            (analyze_jacobian.m);
%     Ch. 5  static forces: gravity torque as -sum J_ci'(m_i g)
%            (gravity_torque_jacobian.m) against gravityTorque;
%     Ch. 6  own iterative Newton-Euler (rne_torques.m) against
%            inverseDynamics, the split tau = M qdd + V + G
%            (decompose_joint_torques.m), symmetry and positive
%            definiteness of M, and M from the Lagrangian kinetic energy
%            (mass_matrix_lagrange.m) against the Newton-Euler M and, with
%            Robotics System Toolbox, against massMatrix.
%   torques is the output of compute_joint_torques (inverseDynamics).
%   report.checks is a pass/fail table, report.passed is true only if all
%   checks pass, and report.inverse_kinematics / report.jacobian /
%   report.decomposition hold the data behind the three figures this
%   function draws.

c = params.checks;
motion = project_result.motion;
time_s = project_result.time_s;
labels = params.robot.joint_labels;
mp = link_mass_properties(params);
num_samples = size(motion.q, 1);

names = strings(0, 1);
values = strings(0, 1);
limits_txt = strings(0, 1);
passed = false(0, 1);

%% Ch. 3: DH table reproduces the forward kinematics
if isempty(params.robot.dh_table)
    add('DH FK = chain FK', 'no DH table', 'table in init_robot_params', ...
        false);
else
    T_dh = dh_forward_kinematics(motion.q, params);
    T_fk = forward_kinematics_tip(motion.q, params);
    diff_T = max(abs(reshape(T_dh - T_fk, [], 1)));
    add('DH FK = chain FK (max element diff)', sprintf('%.2e', diff_T), ...
        sprintf('<= %.0e', c.model_identity_tol_m), ...
        diff_T <= c.model_identity_tol_m);
end

%% Ch. 3: standard frames and "where is the tool?" (Craig 3.8-3.9)
% S_T T = inv(B_S T) * B_W T * W_T T, compared with the goal frames
% S_G T = inv(B_S T) * [R_torch, p_cmd] of the commanded weld path.
if ~isempty(params.robot.dh_table)
    T_S_T = where_is_tool(motion.q, params);
    T_B_S = params.environment.T_base_station;
    T_fk = forward_kinematics_tip(motion.q, params);
    diff_where = 0;
    for k = 1:num_samples
        diff_where = max(diff_where, max(max(abs( ...
            T_B_S * T_S_T(:, :, k) - T_fk(:, :, k)))));
    end
    add('WHERE: B_S T * S_T T = chain FK (max element diff)', ...
        sprintf('%.2e', diff_where), ...
        sprintf('<= %.0e', c.model_identity_tol_m), ...
        diff_where <= c.model_identity_tol_m);

    R_S_G = T_B_S(1:3, 1:3)' * project_result.R_torch;
    p_S_G = (project_result.position_m - T_B_S(1:3, 4)') ...
        * T_B_S(1:3, 1:3);
    p_S_T = squeeze(T_S_T(1:3, 4, :))';
    err_pos = vecnorm(p_S_T - p_S_G, 2, 2);
    err_rot = zeros(num_samples, 1);
    for k = 1:num_samples
        Rrel = R_S_G' * T_S_T(1:3, 1:3, k);
        err_rot(k) = acos(max(-1, min(1, (trace(Rrel) - 1)/2)));
    end
    add('TCP {T} vs goal {G} in station frame {S}: position', ...
        sprintf('%.3f mm', 1e3*max(err_pos)), ...
        sprintf('<= %.2f mm', 1e3*c.max_position_error_m), ...
        max(err_pos) <= c.max_position_error_m);
    add('TCP {T} vs goal {G} in station frame {S}: orientation', ...
        sprintf('%.3f deg', rad2deg(max(err_rot))), ...
        sprintf('<= %.1f deg', rad2deg(c.max_orientation_error_rad)), ...
        max(err_rot) <= c.max_orientation_error_rad);
    weld = project_result.segment_label ~= "air";
    height = [0; abs(p_S_T(weld, 3))];   % [0; ...]: no weld samples -> 0
    add('Weld samples: TCP height above plate (z in {S})', ...
        sprintf('%.3f mm', 1e3*max(height)), ...
        sprintf('<= %.2f mm', 1e3*c.max_position_error_m), ...
        max(height) <= c.max_position_error_m);
    report.where.T_S_T = T_S_T;
    report.where.position_error_m = err_pos;
    report.where.orientation_error_rad = err_rot;
end

%% Ch. 3: actuator space (theta_m = N q)
act = actuator_space(motion, params);
report.actuator_space = table(labels(:), act.gear_ratio(:), ...
    act.peak_joint_rpm(:), act.peak_motor_rpm(:), ...
    'VariableNames', {'Joint', 'GearRatio', 'PeakJoint_rpm', ...
    'PeakMotor_rpm'});

%% Ch. 4: closed-form (Pieper) inverse kinematics, solutions, redundancy
if ~isempty(params.robot.dh_table)
    ik4 = analyze_inverse_kinematics(motion.q, project_result.position_m, ...
        project_result.R_torch, params);
    add('IK existence: wrist centre in reachable shell (max |cos q3|)', ...
        sprintf('%.3f', ik4.max_cos_q3), '< 1', ik4.max_cos_q3 < 1);
    add('Closed-form (Pieper) IK = path joints on reached pose (max |dq|)', ...
        sprintf('%.2e rad', ik4.max_dq_achieved), ...
        sprintf('<= %.0e rad', c.model_identity_tol_rad), ...
        ik4.max_dq_achieved <= c.model_identity_tol_rad);
    add('Closed-form IK on commanded goals vs numerical IK (max |dq|)', ...
        sprintf('%.4f deg', rad2deg(ik4.max_dq_goal)), ...
        sprintf('<= %.1f deg', rad2deg(c.closed_form_ik_joint_tol_rad)), ...
        ik4.max_dq_goal <= c.closed_form_ik_joint_tol_rad);
    add('All 8 branches and q4 self-motion reach the pose (max diff)', ...
        sprintf('%.2e', ik4.max_pose_error), ...
        sprintf('<= %.0e', c.model_identity_tol_m), ...
        ik4.max_pose_error <= c.model_identity_tol_m);
    add('Numerical IK stays on one closed-form branch', ...
        sprintf('%s; %d-%d of 8 in limits', ik4.branch_text, ...
        min(ik4.num_in_limits), max(ik4.num_in_limits)), ...
        'one branch', ik4.branch_constant);
    add('Redundancy: J null space in wrist only (max |n_1..3|)', ...
        sprintf('%.2e', ik4.max_null_arm), ...
        sprintf('<= %.0e', c.model_identity_tol_rad), ...
        ik4.max_null_arm <= c.model_identity_tol_rad);
    report.inverse_kinematics = ik4;
end

%% Ch. 5: Jacobian, singularities, manipulability, velocity mapping
jac = analyze_jacobian(motion, params);
add('Jacobian full rank (6) on every sample', ...
    sprintf('%d of %d samples', nnz(jac.rank == 6), num_samples), ...
    'all', jac.full_rank);
add('Smallest singular value of J', sprintf('%.4f (t = %.2f s)', ...
    jac.min_sigma, time_s(jac.idx_min_sigma)), ...
    sprintf('>= %.3f', c.min_sigma_warn), jac.min_sigma >= c.min_sigma_warn);
add('Velocity map |J_v qd - dp/dt|', ...
    sprintf('%.2e m/s', jac.velocity_check_m_s), ...
    sprintf('<= %.0e m/s', c.velocity_map_tol_m_s), ...
    jac.velocity_check_m_s <= c.velocity_map_tol_m_s);

%% Ch. 6: Newton-Euler against inverseDynamics
tau_rne = rne_torques(motion.q, motion.qd, motion.qdd, params, mp);
diff_rne = max(abs(reshape(tau_rne - torques.total_N_m, [], 1)));
add('Own Newton-Euler = inverseDynamics', sprintf('%.2e N*m', diff_rne), ...
    sprintf('<= %.0e N*m', c.model_identity_tol_N_m), ...
    diff_rne <= c.model_identity_tol_N_m);

dec = decompose_joint_torques(motion, params, mp);
diff_dec = max(abs(reshape(dec.total_N_m - torques.total_N_m, [], 1)));
add('M qdd + V + G = inverseDynamics', sprintf('%.2e N*m', diff_dec), ...
    sprintf('<= %.0e N*m', c.model_identity_tol_N_m), ...
    diff_dec <= c.model_identity_tol_N_m);
add('M symmetric (max |M - M''|)', sprintf('%.2e', dec.max_M_asymmetry), ...
    '<= 1e-10', dec.max_M_asymmetry <= 1e-10);
add('M positive definite (min eigenvalue)', ...
    sprintf('%.4f kg*m^2', dec.min_M_eig), '> 0', dec.min_M_eig > 0);
add('M Newton-Euler = M Lagrange', ...
    sprintf('%.2e', dec.max_M_lagrange_diff), ...
    sprintf('<= %.0e', c.model_identity_tol_N_m), ...
    dec.max_M_lagrange_diff <= c.model_identity_tol_N_m);

%% Ch. 5: gravity torque by tau = J' F; toolbox cross-checks
sub = unique([1:10:num_samples, num_samples]);
diff_g = 0;
diff_M = 0;
has_rst = ~isempty(ver('robotics')) && isfield(project_result, 'robot');
for k = sub
    tau_g = gravity_torque_jacobian(motion.q(k, :), params, mp);
    diff_g = max(diff_g, max(abs(tau_g - torques.gravity_N_m(k, :))));
    if has_rst
        M_rst = massMatrix(project_result.robot, motion.q(k, :));
        M_lag = mass_matrix_lagrange(motion.q(k, :), params, mp);
        diff_M = max(diff_M, max(abs(M_rst(:) - M_lag(:))));
    end
end
add('Gravity -sum J_c''(m g) = gravityTorque', sprintf('%.2e N*m', diff_g), ...
    sprintf('<= %.0e N*m', c.model_identity_tol_N_m), ...
    diff_g <= c.model_identity_tol_N_m);
if has_rst
    add('M Lagrange = massMatrix', sprintf('%.2e', diff_M), ...
        sprintf('<= %.0e', c.model_identity_tol_N_m), ...
        diff_M <= c.model_identity_tol_N_m);
end

report.checks = table(names, values, limits_txt, passed, ...
    'VariableNames', {'Check', 'Value', 'Threshold', 'Passed'});
report.passed = all(passed);
report.jacobian = jac;
report.decomposition = dec;
report.tau_rne_N_m = tau_rne;
report.mass_source = mp.source;

summary = table(labels(:), dec.peak_inertial_N_m(:), ...
    dec.peak_velocity_N_m(:), dec.peak_gravity_N_m(:), ...
    'VariableNames', {'Joint', 'PeakInertial_N_m', 'PeakVelocity_N_m', ...
    'PeakGravity_N_m'});
report.peak_terms = summary;

fprintf(['\n=== Course-model checks (DH, WHERE, closed-form IK, ' ...
    'Jacobian, Newton-Euler, Lagrange) ===\n']);
disp(report.checks);
if isfield(report, 'inverse_kinematics')
    fprintf(['Closed-form IK: path branch %s; q4 self-motion inside ' ...
        'the joint limits spans at least %.0f deg on every sampled pose.\n'], ...
        ik4.branch_text, rad2deg(ik4.min_q4_range_rad));
end
fprintf(['Path extremes: min manipulability %.4g, min position ' ...
    'manipulability %.4g m^3, max position condition number %.1f,\n' ...
    'min |sin q3| (elbow stretch) %.3f, min J4-J7 angle (wrist ' ...
    'alignment) %.1f deg.\n'], jac.min_manipulability, ...
    jac.min_manip_position, jac.max_cond_position, jac.min_elbow_sin, ...
    jac.min_wrist_align_deg);
fprintf('Actuator space (motor = gear ratio x joint), nominal path:\n');
disp(report.actuator_space);
fprintf('Peak torque terms per joint (mass properties: %s):\n', mp.source);
disp(summary);
if report.passed
    fprintf('All course-model checks passed.\n');
else
    fprintf('%d of %d course-model checks FAILED.\n', nnz(~passed), ...
        numel(passed));
end

%% Figures
figure('Name', 'Jacobian measures along the path', ...
    'Position', [160 100 1100 600]);
subplot(3, 1, 1);
plot(time_s, jac.sigma_min, 'LineWidth', 1.2);
hold on;
yline(c.min_sigma_warn, '--r', 'warning level');
grid on;
ylabel('\sigma_{min}(J)');
title('Distance to singularity');
subplot(3, 1, 2);
plot(time_s, jac.manipulability, 'LineWidth', 1.2);
hold on;
plot(time_s, jac.manip_position, 'LineWidth', 1.2);
grid on;
ylabel('w');
legend('w = \surd det(J J^T)', 'w_v (linear part) [m^3]', ...
    'Location', 'best');
title('Yoshikawa manipulability');
subplot(3, 1, 3);
yyaxis left;
plot(time_s, jac.elbow_sin, 'LineWidth', 1.2);
ylabel('|sin q_3|');
yyaxis right;
plot(time_s, jac.wrist_align_deg, 'LineWidth', 1.2);
ylabel('J4-J7 angle [deg]');
grid on;
xlabel('Time [s]');
title('Elbow stretch (0 = boundary singularity), wrist alignment');

if isfield(report, 'inverse_kinematics')
    figure('Name', 'Closed-form IK: redundancy and solutions', ...
        'Position', [170 90 1100 500]);
    t_sub = time_s(ik4.sample_idx);
    subplot(2, 1, 1);
    fill([t_sub; flipud(t_sub)], rad2deg([ik4.q4_interval_rad(:, 1); ...
        flipud(ik4.q4_interval_rad(:, 2))]), [0.85 0.9 1], ...
        'EdgeColor', 'none');
    hold on;
    plot(time_s, rad2deg(motion.q(:, 4)), 'k', 'LineWidth', 1.3);
    grid on;
    ylabel('q_4 [deg]');
    legend('q_4 range inside the joint limits (self-motion)', ...
        'q_4 chosen by the numerical IK', 'Location', 'best');
    title('Redundancy: arm-twist self-motion at a fixed torch pose');
    subplot(2, 1, 2);
    plot(time_s, ik4.cos_q3, 'LineWidth', 1.2);
    hold on;
    stairs(time_s, ik4.num_in_limits / 8, 'LineWidth', 1.2);
    grid on;
    ylim([-1.05 1.05]);
    xlabel('Time [s]');
    legend('cos q_3 (|.| < 1: wrist centre reachable)', ...
        'fraction of the 8 branches inside the limits', 'Location', 'best');
    title('Existence and number of closed-form solutions');
end

figure('Name', 'Torque decomposition M*qdd + V + G', ...
    'Position', [180 80 1100 700]);
for j = 1:numel(labels)
    subplot(4, 2, j);
    plot(time_s, dec.inertial_N_m(:, j), 'LineWidth', 1.1);
    hold on;
    plot(time_s, dec.velocity_N_m(:, j), 'LineWidth', 1.1);
    plot(time_s, dec.gravity_N_m(:, j), 'LineWidth', 1.1);
    plot(time_s, dec.total_N_m(:, j), 'k:', 'LineWidth', 1.3);
    grid on;
    title(labels{j});
    ylabel('N\cdotm');
    if j >= 6
        xlabel('Time [s]');
    end
end
legend({'M(q) qdd', 'V(q, qd)', 'G(q)', 'Total'}, ...
    'Position', [0.6 0.1 0.25 0.1]);
sgtitle(sprintf('Torque decomposition (mass properties: %s)', mp.source));

    function add(name, value, threshold, ok)
        names(end+1, 1) = string(name);
        values(end+1, 1) = string(value);
        limits_txt(end+1, 1) = string(threshold);
        passed(end+1, 1) = ok;
    end
end
