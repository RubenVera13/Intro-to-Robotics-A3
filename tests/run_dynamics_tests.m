function run_dynamics_tests()
%RUN_DYNAMICS_TESTS Hand-calculation checks of the dynamics model.
% Run from the repository root:  run('tests/run_dynamics_tests.m')
% Needs Robotics System Toolbox (link_mass_properties checks run without).

repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo_root, 'matlab'));
params = init_robot_params();
mp = link_mass_properties(params);
g = -params.environment.gravity_m_s2(3);

%% link_mass_properties: a solid cylinder matches the textbook formulas
p = params;
p.dynamics.source = 'placeholder';        % test the placeholder builder
p.dynamics.motor_mass_kg = zeros(1, 7);
p.dynamics.wall_thickness_m = 1;          % ri clamps to 0 -> solid
p.dynamics.torch_mass_kg = 0;
mp_solid = link_mass_properties(p);
r = p.dynamics.link_outer_radius_m(2);
L = norm(p.robot.joint_origins_xyz_m(3, :));
m = p.dynamics.density_kg_m3 * pi * r^2 * L;
assert(abs(mp_solid.mass_kg(2) - m) < 1e-12, 'Cylinder mass wrong.');
assert(norm(mp_solid.com_m(2, :) - [0 0 L/2]) < 1e-12, 'CoM wrong.');
I_expected = [m*(3*r^2 + L^2)/12, m*(3*r^2 + L^2)/12, m*r^2/2, 0 0 0];
assert(norm(mp_solid.inertia_com(2, :) - I_expected) < 1e-12, ...
    'Cylinder inertia about CoM wrong.');
I_origin = I_expected + [m*(L/2)^2, m*(L/2)^2, 0, 0 0 0];
assert(norm(mp_solid.inertia_origin(2, :) - I_origin) < 1e-12, ...
    'Parallel-axis shift wrong.');

%% link_mass_properties: CAD values override the placeholders
p = params;
p.dynamics.source = 'cad';
p.dynamics.cad.mass_kg = (1:7)';
p.dynamics.cad.com_m = [zeros(7, 2), 0.01*(1:7)'];
p.dynamics.cad.inertia_com_kg_m2 = repmat([0.1 0.2 0.3 0 0 0], 7, 1);
mp_cad = link_mass_properties(p);
assert(isequal(mp_cad.mass_kg, (1:7)'), 'CAD masses not used.');
assert(norm(mp_cad.inertia_com(3, :) - [0.1 0.2 0.3 0 0 0]) < 1e-12, ...
    'CAD inertia not used.');

%% import_cad_mass_properties: units, product signs, and combination
% Two point-symmetric components on link 7 (a box-like flange and a torch)
% plus one row per other link. SolidWorks-style products (+integral xy dm)
% in MMGS units must come back as tensor elements in SI.
csv = [tempname '.csv'];
fid = fopen(csv, 'w');
fprintf(fid, '# test file\nlink,component,mass,com_x,com_y,com_z,');
fprintf(fid, 'Ixx,Iyy,Izz,Iyz,Ixz,Ixy,notes\n');
for k = 1:6
    fprintf(fid, '%s,body,%g,0,0,%g,%g,%g,%g,0,0,%g,row %d\n', ...
        params.robot.body_names{k}, 1000*k, 10*k, 2e6, 3e6, 4e6, 5e5, k);
end
fprintf(fid, 'link7_tool,flange,500,0,0,0,1e5,1e5,1e5,0,0,0,\n');
fprintf(fid, 'link7_tool,torch,500,0,0,100,2e5,2e5,1e5,0,0,0, a, b\n');
fclose(fid);
cleanup_csv = onCleanup(@() delete(csv));
cad = import_cad_mass_properties(csv, params.robot.body_names, ...
    'Units', 'mmgs', 'Products', 'solidworks');
assert(abs(cad.mass_kg(3) - 3) < 1e-12, 'MMGS mass not converted.');
assert(norm(cad.com_m(3, :) - [0 0 0.03]) < 1e-12, 'MMGS CoM not converted.');
assert(norm(cad.inertia_com_kg_m2(2, :) - ...
    [2e-3 3e-3 4e-3 0 0 -5e-4]) < 1e-15, ...
    'SolidWorks product of inertia sign not flipped.');
% link 7: 0.5 kg at z = 0 and 0.5 kg at z = 0.1 m -> CoM at 0.05 m,
% Ixx = Iyy = sum(I_own) + 2 * 0.5 * 0.05^2.
assert(abs(cad.mass_kg(7) - 1) < 1e-12, 'Combined mass wrong.');
assert(norm(cad.com_m(7, :) - [0 0 0.05]) < 1e-12, 'Combined CoM wrong.');
I7 = [1e-4 + 2e-4 + 2*0.5*0.05^2, 1e-4 + 2e-4 + 2*0.5*0.05^2, 2e-4, ...
    0 0 0];
assert(norm(cad.inertia_com_kg_m2(7, :) - I7) < 1e-15, ...
    'Combined inertia wrong.');
assert(strcmp(cad.components(end).notes, 'a,b'), 'Notes not kept.');
% The same file read with 'tensor' keeps the sign; a link missing from the
% file, or an impossible inertia, must stop with an error.
cad_t = import_cad_mass_properties(csv, params.robot.body_names, ...
    'Units', 'mmgs', 'Products', 'tensor');
assert(cad_t.inertia_com_kg_m2(2, 6) > 0, 'Tensor products changed sign.');
assert(raises(@() import_cad_mass_properties(csv, ...
    [params.robot.body_names, {'link8'}], 'Units', 'mmgs')), ...
    'Missing link not detected.');
assert(raises(@() import_cad_mass_properties(csv, ...
    params.robot.body_names)), 'MMGS file read as SI not detected.');
fid = fopen(csv, 'a');
fprintf(fid, 'link1_waist,bad,100,0,0,0,1e5,1e5,9e5,0,0,0,\n');
fclose(fid);
assert(raises(@() import_cad_mass_properties(csv, ...
    params.robot.body_names, 'Units', 'mmgs')), ...
    'Triangle-inequality violation not detected.');
% A point-mass row (all inertia zero, e.g. a datasheet motor mass) is
% accepted; the combined link inertia is still checked.
fid = fopen(csv, 'a');
fprintf(fid, 'link2_shoulder,motor,2000,0,0,0,0,0,0,0,0,0,point mass\n');
fclose(fid);
assert(raises(@() import_cad_mass_properties(csv, ...
    params.robot.body_names, 'Units', 'mmgs')), ...
    'Bad row stops the import even with a point mass present.');
fprintf('CAD mass-properties import checks passed.\n');

%% import_cad_mass_properties: point-mass rows combine correctly
csv2 = [tempname '.csv'];
fid = fopen(csv2, 'w');
fprintf(fid, 'link,component,mass,com_x,com_y,com_z,Ixx,Iyy,Izz,Iyz,Ixz,Ixy\n');
for k = 1:7
    fprintf(fid, '%s,tube,1,0,0,0.1,0.01,0.01,0.001,0,0,0\n', ...
        params.robot.body_names{k});
    fprintf(fid, '%s,motor,1,0,0,0,0,0,0,0,0,0\n', params.robot.body_names{k});
end
fclose(fid);
cleanup_csv2 = onCleanup(@() delete(csv2));
cad2 = import_cad_mass_properties(csv2, params.robot.body_names, ...
    'Products', 'tensor');
assert(abs(cad2.mass_kg(1) - 2) < 1e-12 && ...
    norm(cad2.com_m(1, :) - [0 0 0.05]) < 1e-12, 'Point-mass CoM wrong.');
assert(norm(cad2.inertia_com_kg_m2(1, :) - ...
    [0.01 + 2*0.05^2, 0.01 + 2*0.05^2, 0.001, 0 0 0]) < 1e-15, ...
    'Point-mass parallel-axis term wrong.');
fprintf('Point-mass import checks passed.\n');

if isempty(ver('robotics'))
    fprintf('Robotics System Toolbox missing: skipped torque tests.\n');
    return
end
robot = build_welding_robot(params);

%% Static, arm horizontal: shoulder torque = sum(m * g * x_com)
q = zeros(1, 7);
q(2) = pi/2;                         % arm points along +X
expected = 0;
for k = 2:7
    T = getTransform(robot, q, params.robot.body_names{k});
    com_base = T * [mp.com_m(k, :)'; 1];
    expected = expected + mp.mass_kg(k) * g * com_base(1);
end
tau = inverseDynamics(robot, q);
% Gravity pulls the arm down (positive rotation about +Y), so the
% actuator must push back with a negative torque.
assert(abs(tau(2) + expected) < 1e-9, ...
    'Static shoulder torque %.6f, expected %.6f.', tau(2), -expected);
fprintf('Static horizontal shoulder torque: %.3f N*m\n', tau(2));

%% Waist acceleration, arm horizontal: tau1 = alpha * I_about_waist_axis
alpha = 2.0;
qdd = zeros(1, 7);
qdd(1) = alpha;
tau_dyn = inverseDynamics(robot, q, zeros(1, 7), qdd) - ...
    inverseDynamics(robot, q);
% Link 1 spins about its own Z (the waist axis). For links 2-7, rotating the arm +90 deg
% about Y puts each link's X axis vertical, so their CoM inertia about the
% vertical is Ixx, plus m*d^2 for the horizontal distance d to the waist.
% Link 1's CoM may sit off the waist axis (the CAD turret does, by
% 6.9 mm), so it needs its own parallel-axis term.
I_waist = mp.inertia_com(1, 3) + mp.mass_kg(1) * norm(mp.com_m(1, 1:2))^2;
for k = 2:7
    T = getTransform(robot, q, params.robot.body_names{k});
    com_base = T * [mp.com_m(k, :)'; 1];
    d = norm(com_base(1:2));
    I_waist = I_waist + mp.inertia_com(k, 1) + mp.mass_kg(k) * d^2;
end
assert(abs(tau_dyn(1) - alpha*I_waist) < 1e-9, ...
    'Waist torque %.6f, expected %.6f.', tau_dyn(1), alpha*I_waist);
fprintf('Waist inertia with arm horizontal: %.4f kg*m^2\n', I_waist);

%% Course-model functions against Robotics System Toolbox
% geometric_jacobian = geometricJacobian; rne_torques = inverseDynamics;
% Newton-Euler M, V, G = massMatrix, velocityProduct, gravityTorque;
% J'F gravity = gravityTorque. All are the same model, so round-off only.
rng(11);
limits = params.robot.joint_limits_rad;
z7 = zeros(1, 7);
tol = 1e-9;
for trial = 1:10
    q = limits(:, 1)' + rand(1, 7) .* (limits(:, 2) - limits(:, 1))';
    qd = 2*(rand(1, 7) - 0.5);
    qdd = 5*(rand(1, 7) - 0.5);
    J_rst = geometricJacobian(robot, q, 'weld_tip');
    J_own = geometric_jacobian(q, params);
    assert(max(abs(J_rst(:) - J_own(:))) < tol, 'Jacobian mismatch.');
    tau_rst = inverseDynamics(robot, q, qd, qdd);
    tau_own = rne_torques(q, qd, qdd, params, mp);
    assert(max(abs(tau_rst - tau_own)) < tol, ...
        'Newton-Euler mismatch: %s vs %s.', mat2str(tau_own, 6), ...
        mat2str(tau_rst, 6));
    M_own = rne_torques(repmat(q, 7, 1), zeros(7), eye(7), params, mp, ...
        [0 0 0])';
    M_rst = massMatrix(robot, q);
    assert(max(abs(M_own(:) - M_rst(:))) < tol, 'Mass matrix mismatch.');
    V_own = rne_torques(q, qd, z7, params, mp, [0 0 0]);
    assert(max(abs(V_own - velocityProduct(robot, q, qd))) < tol, ...
        'Velocity product mismatch.');
    G_rst = gravityTorque(robot, q);
    assert(max(abs(gravity_torque_jacobian(q, params, mp) - G_rst)) < tol, ...
        'J''F gravity torque mismatch.');
end
fprintf(['Own Jacobian, Newton-Euler, M, V and J''F gravity match the ' ...
    'toolbox.\n']);

fprintf('All dynamics tests passed.\n');
end

function tf = raises(fn)
tf = false;
try
    fn();
catch
    tf = true;
end
end
