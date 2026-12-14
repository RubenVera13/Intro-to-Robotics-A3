function run_torque_sizing_tests()
%RUN_TORQUE_SIZING_TESTS Tests of the torque and sizing analysis functions.
% Run from the repository root:  run('tests/run_torque_sizing_tests.m')
% Core MATLAB only (also runs in GNU Octave): set_tool_payload,
% static_gravity_worst, torque_analysis and check_path_collisions are
% checked against hand calculations and identities on a synthetic motion.

repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo_root, 'matlab'));
params = init_robot_params();
assert(strcmpi(params.dynamics.source, 'cad'), ...
    'These tests expect params.dynamics.source = ''cad''.');
cases = params.analysis.torch_cases;
nominal = cases(strcmp({cases.name}, params.analysis.nominal_torch_case));
rng(11);

%% set_tool_payload: the nominal case reproduces the CSV link 7
p_nom = set_tool_payload(params, nominal);
d7 = [p_nom.dynamics.cad.mass_kg(7) - params.dynamics.cad.mass_kg(7), ...
    p_nom.dynamics.cad.com_m(7, :) - params.dynamics.cad.com_m(7, :), ...
    p_nom.dynamics.cad.inertia_com_kg_m2(7, :) - ...
    params.dynamics.cad.inertia_com_kg_m2(7, :)];
assert(max(abs(d7)) < 1e-12, 'Nominal tool case changes link 7 (%.3g).', ...
    max(abs(d7)));
for k = 1:6
    assert(isequal(p_nom.dynamics.cad.inertia_com_kg_m2(k, :), ...
        params.dynamics.cad.inertia_com_kg_m2(k, :)), ...
        'set_tool_payload touched link %d.', k);
end
fprintf('Nominal tool case reproduces CSV link 7.\n');

%% set_tool_payload: mass, CoM and inertia about the link origin
comps = params.dynamics.cad.components;
torch = comps(strcmp({comps.link}, 'link7_tool') & ...
    strcmp({comps.component}, 'torch'));
mp0 = link_mass_properties(params);
for c = 1:numel(cases)
    pc = set_tool_payload(params, cases(c));
    mpc = link_mass_properties(pc);
    m_new = cases(c).mass_kg;
    dm = mpc.mass_kg(7) - mp0.mass_kg(7);
    assert(abs(dm - (m_new - torch.mass_kg)) < 1e-12, ...
        '%s: link 7 mass change wrong.', cases(c).name);
    if isempty(cases(c).com_z_m)
        cz = torch.com_m(3);
    else
        cz = cases(c).com_z_m;
    end
    % First moment about the link origin.
    dmc = mpc.mass_kg(7)*mpc.com_m(7, 3) - mp0.mass_kg(7)*mp0.com_m(7, 3);
    assert(abs(dmc - (m_new*cz - torch.mass_kg*torch.com_m(3))) < 1e-12, ...
        '%s: link 7 CoM wrong.', cases(c).name);
    % Ixx about the link origin changes by the tool's own contribution.
    if isempty(cases(c).rod_length_m)
        Ixx_t = torch.inertia_com_kg_m2(1) * m_new / torch.mass_kg;
    else
        Ixx_t = m_new * cases(c).rod_length_m^2 / 12;
    end
    dI = mpc.inertia_origin(7, 1) - mp0.inertia_origin(7, 1);
    dI_exp = (Ixx_t + m_new*cz^2) - ...
        (torch.inertia_com_kg_m2(1) + torch.mass_kg*torch.com_m(3)^2);
    assert(abs(dI - dI_exp) < 1e-12, '%s: link 7 inertia wrong (%.3g).', ...
        cases(c).name, dI - dI_exp);
    assert(all(eig(vec_to_tensor(mpc.inertia_com(7, :))) > 0), ...
        '%s: link 7 inertia not positive definite.', cases(c).name);
end
fprintf('Tool cases: mass, CoM and inertia match hand calculations.\n');

%% Time scaling: tau(s) = G + s^2 (tau(1) - G), exactly
mp = link_mass_properties(params);
lim = params.robot.joint_limits_rad;
q = lim(:, 1)' + rand(20, 7) .* (lim(:, 2) - lim(:, 1))';
qd = randn(20, 7);
qdd = 3*randn(20, 7);
z = zeros(20, 7);
G = rne_torques(q, z, z, params, mp);
tau1 = rne_torques(q, qd, qdd, params, mp);
for s = [0.5 2 3]
    tau_s = rne_torques(q, s*qd, s^2*qdd, params, mp);
    err = max(max(abs(tau_s - (G + s^2*(tau1 - G)))));
    assert(err < 1e-9, 'Time-scaling identity fails for s = %g (%.3g).', ...
        s, err);
end
fprintf('Time-scaling identity tau(s) = G + s^2 (M qdd + V) holds.\n');

%% static_gravity_worst: arm horizontal is the shoulder's worst pose
[st, q_worst] = static_gravity_worst(params, mp);
assert(all(st >= 0) && numel(st) == 7, 'Static worst has wrong shape.');
qh = zeros(1, 7);
qh(2) = pi/2;
Gh = abs(rne_torques(qh, zeros(1, 7), zeros(1, 7), params, mp));
assert(st(2) >= Gh(2) - 1e-9, ...
    'Static worst shoulder below the horizontal-arm torque.');
assert(st(1) < 1e-9 && st(7) < 1e-6, ...
    'Waist / tool roll should carry no gravity torque.');
for j = 1:7
    in_lim = q_worst(j, :) >= lim(:, 1)' - 1e-12 & ...
        q_worst(j, :) <= lim(:, 2)' + 1e-12;
    assert(all(in_lim), 'Worst pose of joint %d outside the limits.', j);
end
fprintf('Static worst case: shoulder %.2f N*m (horizontal %.2f N*m).\n', ...
    st(2), Gh(2));

%% torque_analysis on a synthetic motion
N = 300;
dt = params.trajectory.sample_time_s;
t = (0:N-1)' * dt;
q0 = params.ik.initial_guess_rad;
w = 2*pi*[0.3 0.5 0.4 0.2 0.6 0.7 0.9];
amp = [0.3 0.2 0.3 0.4 0.3 0.2 0.5];
pr.time_s = t;
pr.motion.q = q0 + amp .* sin(w .* t);
pr.motion.qd = amp .* w .* cos(w .* t);
pr.motion.qdd = -amp .* w.^2 .* sin(w .* t);
lab = repmat({'air'}, N, 1);
lab(31:100) = {'plus'};
lab(121:200) = {'circle'};
lab(221:290) = {'star'};
pr.segment_label = lab;
ta = torque_analysis(pr, params);
assert(strcmp(ta.status, 'PROVISIONAL') == ~params.dynamics.cad.report_ready, ...
    'Status label wrong.');
tau_ref = rne_torques(pr.motion.q, pr.motion.qd, pr.motion.qdd, params, mp);
assert(max(max(abs(ta.nominal.link_N_m - tau_ref))) < 1e-9, ...
    'Nominal link torque differs from rne_torques.');
assert(max(max(abs(ta.nominal.gravity_N_m + ta.nominal.dynamic_N_m - ...
    tau_ref))) < 1e-9, 'Gravity + motion split does not add up.');
J_rotor = params.dynamics.actuator.rotor_inertia_out_kg_m2(:)';
assert(max(max(abs(ta.nominal.actuator_N_m - tau_ref - ...
    pr.motion.qdd .* J_rotor))) < 1e-12, 'Rotor inertia term wrong.');
assert(max(abs(max(ta.shapes.peak_N_m, [], 1) - ta.nominal.peak_N_m)) ...
    < 1e-12, 'Shape peaks do not cover the path peak.');
assert(abs(ta.shapes.duration_s(1) - 70*dt) < 1e-12 && ...
    abs(ta.shapes.duration_s(2) - 80*dt) < 1e-12, 'Shape durations wrong.');
f1 = find(ta.speed.factors == 1);
assert(max(abs(ta.speed.peak_N_m(f1, :) - ta.nominal.peak_N_m)) < 1e-12, ...
    'Speed factor 1 differs from nominal.');
fx = find(ta.speed.factors == 2);
tau_x2 = rne_torques(pr.motion.q, 2*pr.motion.qd, 4*pr.motion.qdd, ...
    params, mp);
assert(max(abs(ta.speed.peak_N_m(fx, :) - max(abs(tau_x2), [], 1))) ...
    < 1e-9, 'Speed factor 2 differs from a direct Newton-Euler run.');
k = ta.nominal_torch_index;
assert(max(max(abs(ta.torch(k).peak_N_m - ta.speed.peak_N_m))) < 1e-12, ...
    'Nominal tool case differs from the speed study.');
heavy = find(strcmp({ta.torch.name}, 'heavy_3p25kg'));
light = find(strcmp({ta.torch.name}, 'neck_only_0p80kg'));
assert(ta.torch(heavy).static_worst_N_m(2) > ...
    ta.torch(k).static_worst_N_m(2) && ta.torch(light).static_worst_N_m(2) ...
    < ta.torch(k).static_worst_N_m(2), ...
    'Shoulder static torque does not grow with the tool mass.');
a = params.dynamics.actuator;
z = ta.sizing(k);
assert(max(abs(z.margin_peak - a.max_torque_N_m(:)' ./ ...
    max(max(ta.torch(k).peak_actuator_N_m, [], 1), ...
    ta.torch(k).static_worst_N_m))) < 1e-12, 'Peak margin wrong.');
assert(isequal(z.passed, z.margin_peak >= a.safety_factor & ...
    z.margin_rms >= a.safety_factor & z.margin_speed >= a.safety_factor), ...
    'Sizing pass flags wrong.');
p_ph = params;
p_ph.dynamics.source = 'placeholder';
ta_ph = torque_analysis(pr, p_ph);
assert(strcmp(ta_ph.status, 'PLACEHOLDER'), 'Placeholder not labelled.');
fprintf('torque_analysis checks passed.\n');

%% check_path_collisions: exact clearances in known poses
% Zero pose (arm straight up): the turntable bottom is 62 mm above the
% floor, and nothing is near the workpiece.
coll = check_path_collisions(zeros(1, 7), params);
i_tt = strcmp(coll.primitive_names, 'link1_turntable');
assert(abs(coll.min_clearance_m(i_tt, 3) - 0.062) < 1e-12, ...
    'Turntable-floor clearance %.6f, expected 0.062.', ...
    coll.min_clearance_m(i_tt, 3));
assert(coll.min_arm_m > 0.05 && coll.min_torch_m > 0.5, ...
    'Zero pose should be far from the workpiece.');
% Arm horizontal (q2 = 90 deg) with the tool pointing down (q5 = 90 deg):
% the wrist center is at (0.70, 0, 0.30) and the end of the torch cone at
% z = 0.30 - 0.145 = 0.155. A small plate with its top at z = 0.150 below
% it gives a torch clearance of exactly 5 mm.
pt = params;
pt.environment.workpiece_center_m = [0.70 0 0.150];
pt.environment.workpiece_size_m = [0.05 0.05 0.02];
pt.environment.table_box_m = [5 6 5 6 0 0.1];
qd_pose = [0 pi/2 0 0 pi/2 0 0];
T = forward_kinematics_tip(qd_pose, pt);
assert(norm(T(1:3, 4) - [0.70; 0; 0.15]) < 1e-12, 'Test pose wrong.');
coll = check_path_collisions(qd_pose, pt);
i_cone = strcmp(coll.primitive_names, 'torch_cone');
assert(abs(coll.min_clearance_m(i_cone, 1) - 0.005) < 1e-12, ...
    'Torch cone clearance %.6f, expected 0.005.', ...
    coll.min_clearance_m(i_cone, 1));
assert(abs(coll.min_torch_m - 0.005) < 1e-12 && ...
    ~isempty(strfind(coll.torch_where, 'torch_cone vs workpiece')), ...
    'Torch minimum not reported.');
assert(coll.checks(2).passed, 'A 5 mm torch clearance should pass.');
% Raise the plate into the torch: penetration is negative and fails.
pt.environment.workpiece_center_m(3) = 0.165;
coll = check_path_collisions(qd_pose, pt);
assert(coll.min_torch_m < -0.009 && ~coll.passed, ...
    'Torch penetration not detected.');
% Self-collision screen: with no pairs skipped, neighbouring solids that
% share a joint overlap and must be reported.
ps = params;
ps.collision.skip_link_pairs = zeros(0, 2);
coll = check_path_collisions(zeros(1, 7), ps);
assert(coll.min_self_m < 0, 'Self-collision screen missed an overlap.');
coll = check_path_collisions(zeros(1, 7), params);
assert(coll.min_self_m > 0, ...
    'Zero pose should pass the self-collision screen (%.4f m, %s).', ...
    coll.min_self_m, coll.self_where);
fprintf('check_path_collisions checks passed.\n');
fprintf('All analysis tests passed.\n');
end

function I = vec_to_tensor(v)
I = [v(1) v(6) v(5); v(6) v(2) v(4); v(5) v(4) v(3)];
end
