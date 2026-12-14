function run_model_tests()
%RUN_MODEL_TESTS Tests of the course-model functions (DH, Jacobian, dynamics).
% Run from the repository root:  run('tests/run_model_tests.m')
% Core MATLAB only: dh_forward_kinematics, geometric_jacobian,
% rne_torques, mass_matrix_lagrange, gravity_torque_jacobian and
% decompose_joint_torques are checked against each other and against
% hand calculations. tests/run_dynamics_tests.m compares them with
% Robotics System Toolbox.

repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo_root, 'matlab'));
params = init_robot_params();
mp = link_mass_properties(params);
rng(7);
limits = params.robot.joint_limits_rad;
rand_q = @(n) limits(:, 1)' + rand(n, 7) .* (limits(:, 2) - limits(:, 1))';
z7 = zeros(1, 7);

%% DH table: same tip pose as the chain FK at zero and at random poses
assert(~isempty(params.robot.dh_table), 'DH table missing.');
T_dh = dh_forward_kinematics(z7, params);
T_fk = forward_kinematics_tip(z7, params);
assert(max(abs(T_dh(:) - T_fk(:))) < 1e-12, 'DH FK wrong at zero pose.');
q = [rand_q(200); 2*pi*(rand(50, 7) - 0.5)];
T_dh = dh_forward_kinematics(q, params);
T_fk = forward_kinematics_tip(q, params);
diff_dh = max(abs(T_dh(:) - T_fk(:)));
assert(diff_dh < 1e-12, 'DH FK differs from chain FK by %.3g.', diff_dh);
% Joint 1 frame from DH sits at the waist height, z1 along base Z.
[~, T_links] = dh_forward_kinematics(z7, params);
assert(norm(T_links(1:3, 4, 1) - [0; 0; params.robot.dh_table(1, 3)]) ...
    < 1e-12 && norm(T_links(1:3, 3, 1) - [0; 0; 1]) < 1e-12, ...
    'DH frame 1 is misplaced.');
fprintf('DH forward kinematics matches the chain FK (%.1e).\n', diff_dh);

%% geometric_jacobian: columns match finite differences of the FK
h = 1e-6;
for trial = 1:5
    q0 = rand_q(1);
    J = geometric_jacobian(q0, params);
    T0 = forward_kinematics_tip(q0, params);
    J_fd = zeros(6, 7);
    for j = 1:7
        dq = z7;
        dq(j) = h;
        Tp = forward_kinematics_tip(q0 + dq, params);
        Tm = forward_kinematics_tip(q0 - dq, params);
        J_fd(4:6, j) = (Tp(1:3, 4) - Tm(1:3, 4)) / (2*h);
        S = (Tp(1:3, 1:3) - Tm(1:3, 1:3)) / (2*h) * T0(1:3, 1:3)';
        J_fd(1:3, j) = [S(3, 2); S(1, 3); S(2, 1)];   % omega from skew(S)
    end
    err = max(abs(J(:) - J_fd(:)));
    assert(err < 1e-7, 'Jacobian differs from finite differences by %.3g.', ...
        err);
end
% A point Jacobian of link 7 at the tip offset equals the tip Jacobian.
J_pt = geometric_jacobian(q0, params, 7, params.robot.weld_tip_offset_xyz_m);
assert(max(abs(J_pt(:) - J(:))) < 1e-12, 'Point Jacobian mismatch.');
fprintf('Geometric Jacobian matches finite differences.\n');

%% Singularities: stretched elbow loses rank, a weld pose does not
q_stretch = deg2rad([0 20 0 0 60 10 0]);
s = svd(geometric_jacobian(q_stretch, params));
assert(s(end) < 1e-9, 'Stretched arm should be singular (sigma %.3g).', ...
    s(end));
q_weld = deg2rad([0 20 100 0 60 0 0]);
s = svd(geometric_jacobian(q_weld, params));
assert(s(end) > 0.05, 'Weld pose should be well conditioned.');
% With the wrist aligned (q5 = q6 = 0, J4 parallel to J7) the seventh
% joint keeps the 6x7 Jacobian at full rank.
q_align = deg2rad([0 20 100 0 0 0 0]);
s = svd(geometric_jacobian(q_align, params));
assert(s(end) > 0.05, 'Redundant arm should stay full rank.');
fprintf('Singularity checks passed.\n');

%% analyze_jacobian: velocity mapping v = J*qd on a smooth motion
dt = params.trajectory.sample_time_s;
t = (0:dt:2)';
mid = mean(limits, 2)';
q_t = mid + 0.3*sin(2*pi*0.5*t + (1:7));
motion.q = q_t;
motion.qd = 0.3*2*pi*0.5*cos(2*pi*0.5*t + (1:7));
motion.qdd = -0.3*(2*pi*0.5)^2*sin(2*pi*0.5*t + (1:7));
jac = analyze_jacobian(motion, params);
assert(jac.velocity_check_m_s < 1e-3, 'Velocity mapping error %.3g m/s.', ...
    jac.velocity_check_m_s);
assert(abs(jac.manipulability(1) - ...
    sqrt(det(geometric_jacobian(q_t(1, :), params) * ...
    geometric_jacobian(q_t(1, :), params)'))) < 1e-10, ...
    'Manipulability is not sqrt(det(J*J'')).');
fprintf('Velocity mapping error: %.2e m/s.\n', jac.velocity_check_m_s);

%% Statics: gravity torque by J'F equals Newton-Euler at rest
for trial = 1:5
    q0 = rand_q(1);
    tau_ne = rne_torques(q0, z7, z7, params, mp);
    tau_jf = gravity_torque_jacobian(q0, params, mp);
    assert(max(abs(tau_ne - tau_jf)) < 1e-10, ...
        'Gravity torque: Newton-Euler %s, J''F %s.', mat2str(tau_ne, 6), ...
        mat2str(tau_jf, 6));
end
% Hand check, arm horizontal: shoulder torque = -sum(m_k g x_com,k).
q_h = z7;
q_h(2) = pi/2;
g = -params.environment.gravity_m_s2(3);
kin = link_kinematics(q_h, params);
expected = 0;
for k = 2:7
    c = kin.T_link(:, :, k) * [mp.com_m(k, :)'; 1];
    expected = expected + mp.mass_kg(k) * g * c(1);
end
tau = rne_torques(q_h, z7, z7, params, mp);
assert(abs(tau(2) + expected) < 1e-9, 'Static shoulder torque wrong.');
fprintf('Static torques: J''F = Newton-Euler; shoulder %.3f N*m.\n', tau(2));

%% Mass matrix: Newton-Euler columns = Lagrangian kinetic energy form
for trial = 1:5
    q0 = rand_q(1);
    M_ne = rne_torques(repmat(q0, 7, 1), zeros(7), eye(7), params, mp, ...
        [0 0 0])';
    M_lag = mass_matrix_lagrange(q0, params, mp);
    assert(max(abs(M_ne(:) - M_lag(:))) < 1e-10, ...
        'Mass matrix: Newton-Euler and Lagrange differ.');
    assert(max(abs(reshape(M_ne - M_ne', [], 1))) < 1e-10, 'M not symmetric.');
    assert(min(eig(M_lag)) > 0, 'M not positive definite.');
end
fprintf('Mass matrix: Newton-Euler = Lagrange, symmetric, positive definite.\n');

%% Decomposition: M*qdd + V + G = Newton-Euler total
dec = decompose_joint_torques(motion, params, mp);
tau = rne_torques(motion.q, motion.qd, motion.qdd, params, mp);
assert(max(abs(reshape(dec.total_N_m - tau, [], 1))) < 1e-10, ...
    'Decomposition does not add up to the total torque.');
assert(dec.max_M_lagrange_diff < 1e-10 && dec.min_M_eig > 0, ...
    'Decomposition mass-matrix checks failed.');

%% Power balance: d/dt(1/2 qd' M qd) = qd' (tau - G)
% Independent check of the velocity terms V(q, qd): with
% tau = M qdd + V + G, the skew symmetry of (dM/dt - 2C) gives
% dK/dt = qd' (tau - G) for any motion.
num = numel(t);
K = zeros(num, 1);
P = zeros(num, 1);
for k = 1:num
    M = mass_matrix_lagrange(motion.q(k, :), params, mp);
    K(k) = 0.5 * motion.qd(k, :) * M * motion.qd(k, :)';
    P(k) = motion.qd(k, :) * (tau(k, :) - dec.gravity_N_m(k, :))';
end
dK = gradient(K, dt);
err = max(abs(dK(3:end-2) - P(3:end-2)));
% The central difference of K has an O(dt^2) error of its own.
assert(err < 5e-3 * max(abs(P)) + 1e-9, ...
    'Power balance error %.3g W (peak power %.3g W).', err, max(abs(P)));
fprintf('Power balance dK/dt = qd''(tau - G): error %.2e W of %.2f W.\n', ...
    err, max(abs(P)));

%% Velocity terms: Newton-Euler V = Lagrange (Christoffel symbols of M)
for trial = 1:3
    q0 = rand_q(1);
    qd0 = 2*(rand(1, 7) - 0.5);
    V_ne = rne_torques(q0, qd0, z7, params, mp, [0 0 0]);
    V_lag = velocity_terms_lagrange(q0, qd0, params, mp);
    err = max(abs(V_ne - V_lag));
    assert(err < 1e-6, 'V: Newton-Euler %s, Lagrange %s.', ...
        mat2str(V_ne, 6), mat2str(V_lag, 6));
end
fprintf('Velocity terms: Newton-Euler = Lagrange (%.1e N*m).\n', err);

%% Standard frames and WHERE (Craig 3.8-3.9): S_T T = inv(B_S T) B_W T W_T T
T_B_S = params.environment.T_base_station;
[T_S_T, T_B_W] = where_is_tool(z7, params);
% Zero pose: wrist centre at d1 + a2 + d4 on the base Z axis, tool 0.15 m
% above it; in {S} that is shifted by the plate's top-face centre.
w0 = params.robot.dh_table(1, 3) + params.robot.dh_table(3, 1) + ...
    params.robot.dh_table(4, 3);
assert(norm(T_B_W(1:3, 4) - [0; 0; w0]) < 1e-12, 'Wrist frame misplaced.');
p_expected = [0; 0; w0 + params.robot.dh_tool_d_m] - T_B_S(1:3, 4);
assert(norm(T_S_T(1:3, 4) - p_expected) < 1e-12, ...
    'Tool in station frame wrong at the zero pose.');
q = rand_q(50);
T_S_T = where_is_tool(q, params);
T_fk = forward_kinematics_tip(q, params);
err = 0;
for k = 1:size(q, 1)
    err = max(err, max(max(abs(T_B_S * T_S_T(:, :, k) - T_fk(:, :, k)))));
end
assert(err < 1e-12, 'WHERE differs from the chain FK by %.3g.', err);
% Closed-form wrist centre from 0_4 T: rho = a2 sin q2 + d4 sin(q2 + q3).
[~, T_B_W] = where_is_tool(q, params);
d1 = params.robot.dh_table(1, 3);
a2 = params.robot.dh_table(3, 1);
d4 = params.robot.dh_table(4, 3);
rho = a2*sin(q(:, 2)) + d4*sin(q(:, 2) + q(:, 3));
p_w = [cos(q(:, 1)).*rho, sin(q(:, 1)).*rho, ...
    d1 + a2*cos(q(:, 2)) + d4*cos(q(:, 2) + q(:, 3))];
err_w = max(max(abs(squeeze(T_B_W(1:3, 4, :))' - p_w)));
assert(err_w < 1e-12, 'Closed-form wrist centre off by %.3g m.', err_w);
fprintf('WHERE equation and closed-form wrist centre (%.1e, %.1e).\n', ...
    err, err_w);

%% Actuator space: theta_m = N q
mot.q = q;
mot.qd = q;
act = actuator_space(mot, params);
assert(isequal(size(act.theta_m_rad), size(q)), 'Actuator space size.');
assert(max(max(abs(act.theta_m_rad ./ ...
    params.dynamics.actuator.gear_ratio - q))) < 1e-12, ...
    'Actuator space mapping is not theta_m = N q.');
fprintf('Actuator space: theta_m = N q with N = %s.\n', ...
    mat2str(act.gear_ratio));

fprintf('All model tests passed.\n');
end
