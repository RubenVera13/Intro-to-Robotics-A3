function run_design_verification_tests()
%RUN_DESIGN_VERIFICATION_TESTS Tests of the integrated design verification functions.
% Run from the repository root:  run('tests/run_design_verification_tests.m')
% Core MATLAB only (also runs in GNU Octave): arm_dynamics_terms,
% closed_loop_sim, dls_ik_pose, workspace_analysis, design_study,
% project_requirements and verification_matrix on synthetic inputs.

repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo_root, 'matlab'));
params = init_robot_params();
rng(10);

%% arm_dynamics_terms = rne_torques, mass_matrix_lagrange, Jacobian
mp = link_mass_properties(params);
model = arm_dynamics_terms(params, mp);
lim = params.robot.joint_limits_rad;
for trial = 1:5
    q = (lim(:, 1) + rand(7, 1) .* (lim(:, 2) - lim(:, 1)))';
    qd = randn(1, 7);
    qdd = randn(1, 7);
    tau = arm_dynamics_terms(model, q, qd, qdd);
    tau_rne = rne_torques(q, qd, qdd, params, mp);
    assert(max(abs(tau' - tau_rne)) < 1e-10, ...
        'arm_dynamics_terms torque differs from rne_torques.');
    [M, h, Jv, p_tip] = arm_dynamics_terms(model, q, qd);
    assert(max(abs(M(:) - reshape(mass_matrix_lagrange(q, params, mp), ...
        [], 1))) < 1e-10, 'M differs from mass_matrix_lagrange.');
    assert(max(abs(M * qdd' + h - tau)) < 1e-10, 'tau ~= M qdd + h.');
    J = geometric_jacobian(q, params);
    assert(max(max(abs(J(4:6, :) - Jv))) < 1e-12, 'Tip Jacobian differs.');
    T = forward_kinematics_tip(q, params);
    assert(norm(T(1:3, 4) - p_tip) < 1e-12, 'Tip position differs.');
end
fprintf('arm_dynamics_terms matches Newton-Euler, Lagrange and J.\n');

%% dls_ik_pose: recovers a reachable pose inside the limits
margin = params.checks.joint_limit_margin_rad;
for trial = 1:5
    q_true = (lim(:, 1) + margin + 0.1 + rand(7, 1) .* ...
        (lim(:, 2) - lim(:, 1) - 2*margin - 0.2))';
    q_true(3) = 0.4 + rand * 1.8;          % keep the elbow bent
    T = forward_kinematics_tip(q_true, params);
    q0 = q_true + 0.15 * randn(1, 7);
    [q, ok, info] = dls_ik_pose(q0, T(1:3, 4), T(1:3, 3), params, ...
        struct('max_iter', 500));
    assert(ok, 'dls_ik_pose did not converge (%.2e m, %.2e rad).', ...
        info.pos_error_m, info.axis_error_rad);
    T2 = forward_kinematics_tip(q, params);
    assert(norm(T2(1:3, 4) - T(1:3, 4)) < 2e-5, 'DLS position error.');
    assert(all(q >= lim(:, 1)' + margin - 1e-12 & ...
        q <= lim(:, 2)' - margin + 1e-12), 'DLS result outside limits.');
end
fprintf('dls_ik_pose checks passed.\n');

%% Synthetic weld line on the plate with the torch orientation
tilt = params.ik.torch_tilt_rad;
z_tool = [sin(tilt); 0; -cos(tilt)];
y_tool = [0; 1; 0];
R_torch = [cross(y_tool, z_tool), y_tool, z_tool];
c = params.environment.workpiece_center_m;
dt = params.trajectory.sample_time_s;
t = (0:dt:1.5)';
sx = 0.08 * (10*(t/t(end)).^3 - 15*(t/t(end)).^4 + 6*(t/t(end)).^5);
path = [c(1) - 0.04 + sx, c(2) + 0*t, c(3) + 0*t];
q = zeros(numel(t), 7);
q_prev = params.ik.initial_guess_rad;
for n = 1:numel(t)
    [q(n, :), ok] = dls_ik_pose(q_prev, path(n, :), R_torch(:, 3), ...
        params, struct('max_iter', 600));
    assert(ok, 'Synthetic weld line not solvable at sample %d.', n);
    q_prev = q(n, :);
end
p1 = params;
p1.motion.smoothing_window_samples = 1;
motion = compute_joint_derivatives(q, dt, p1);

%% closed_loop_sim: nominal tracking, disturbance rejection, saturation
cases = params.control.cases;
nominal = cases(strcmp({cases.name}, 'nominal'));
cl = closed_loop_sim(motion, t, params, nominal);
assert(cl.metrics.peak_tcp_error_m < 0.05e-3, ...
    'Nominal closed loop: peak TCP error %.4f mm.', ...
    1e3*cl.metrics.peak_tcp_error_m);
assert(all(cl.metrics.saturated_fraction == 0), 'Nominal case saturates.');
% The controller torque reproduces the inverse dynamics of the reference
% (exact model, error ~ 0): compare the shoulder at the stored samples.
k = round(numel(cl.time_s) / 2);
tau_ref = arm_dynamics_terms(model, cl.q_ref(k, :), ...
    interp1(t, motion.qd, cl.time_s(k)), interp1(t, motion.qdd, ...
    cl.time_s(k))) + params.dynamics.actuator.rotor_inertia_out_kg_m2(:) .* ...
    interp1(t, motion.qdd, cl.time_s(k))';
assert(abs(cl.tau_N_m(k, 2) - tau_ref(2)) < 0.5, ...
    'Controller torque far from inverse dynamics (%.3f vs %.3f N*m).', ...
    cl.tau_N_m(k, 2), tau_ref(2));

dist = nominal;
dist.force_N = [0 20 0];
dist.force_window_s = [0.3 0.8];
cl_d = closed_loop_sim(motion, t, params, dist);
assert(cl_d.metrics.peak_tcp_error_force_m > ...
    cl.metrics.peak_tcp_error_m, 'The step force had no effect.');
assert(isfinite(cl_d.metrics.settle_on_s) && ...
    isfinite(cl_d.metrics.settle_off_s), ...
    'Integral action did not remove the step-force error.');

stress = cases(strcmp({cases.limit_mode}, 'fraction_of_peak'));
cl_s = closed_loop_sim(motion, t, params, stress(1), struct('t_end_s', 0.5));
assert(max(cl_s.metrics.saturated_fraction) > 0, ...
    'Stress case did not saturate.');
assert(all(cl_s.metrics.peak_tau_N_m <= cl_s.metrics.tau_limit_N_m + 1e-9), ...
    'Torque exceeded the saturation limit.');

noisy = nominal;
noisy.noise_std_rad = 2e-5;
cl_n1 = closed_loop_sim(motion, t, params, noisy, struct('t_end_s', 0.3));
cl_n2 = closed_loop_sim(motion, t, params, noisy, struct('t_end_s', 0.3));
assert(isequal(cl_n1.tau_N_m, cl_n2.tau_N_m), ...
    'Sensor noise is not reproducible (seed).');
fprintf('closed_loop_sim checks passed.\n');

%% workspace_analysis (coarse)
ws = workspace_analysis(params, path, R_torch, ...
    struct('num_samples', 500, 'grid_step_m', 0.10));
assert(size(ws.cloud_m, 1) == 500, 'Workspace sample count.');
reach = max(vecnorm(ws.cloud_m - [0 0 params.robot.joint_origins_xyz_m(1, 3)], ...
    2, 2));
assert(reach <= sum(params.robot.joint_origins_xyz_m(3:7, 3)) + ...
    params.robot.weld_tip_offset_xyz_m(3) + 1e-9, ...
    'Sampled tip beyond the geometric reach.');
assert(ws.coverage == 1, 'Coarse task grid not fully reached (%.2f).', ...
    ws.coverage);
fprintf('workspace_analysis checks passed.\n');

%% design_study: rev. C point, constant-mass stretch for k = 1
ds = design_study(params, path, R_torch, struct('path_stride', 5, ...
    'upper_arm_m', [0.35 0.40], 'forearm_m', 0.35));
assert(~isempty(ds.current_index), 'Rev. C design not in the sweep.');
assert(ds.feasible(ds.current_index), 'Rev. C infeasible on the test path.');
assert(numel(ds.phi) == 2 && all(ds.phi > 0), 'Design objective missing.');
fprintf('design_study checks passed.\n');

%% project_requirements and verification_matrix
R = project_requirements(params);
ids = {R.id};
assert(numel(unique(ids)) == numel(ids), 'Duplicate requirement IDs.');
assert(numel(R) == 16, 'Expected 16 requirements, found %d.', numel(R));
vm = verification_matrix(struct(), params);
assert(all(strcmp({vm.status}, 'NOT RUN')), ...
    'Empty evidence must give NOT RUN.');
ev = struct();
ev.control = [cl, cl_d];
ev.control_cases = [nominal, dist];
ev.control_cases(2).requirement = true;
vm = verification_matrix(ev, params);
r12 = vm(strcmp({vm.id}, 'R12'));
r13 = vm(strcmp({vm.id}, 'R13'));
r14 = vm(strcmp({vm.id}, 'R14'));
assert(any(strcmp(r12.status, {'PASS', 'FAIL'})), 'R12 not evaluated.');
assert(strcmp(r13.status, 'PASS'), 'R13 should pass (%s).', r13.value);
assert(strcmp(r14.status, 'PASS'), 'R14 should pass.');
ev.control(1).metrics.saturated_fraction(2) = 0.01;
vm = verification_matrix(ev, params);
assert(strcmp(vm(strcmp({vm.id}, 'R14')).status, 'FAIL'), ...
    'R14 must fail when a requirement case saturates.');
fprintf('verification_matrix checks passed.\n');
fprintf('All design verification tests passed.\n');
end
