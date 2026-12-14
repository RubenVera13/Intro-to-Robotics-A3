%% run_simulation.m — Project entry point
% 1. Path generation and IK, with verification (check_ik_result).
% 2. Joint torques from MATLAB inverseDynamics (compute_joint_torques).
% 2b. Course-model checks (course_analysis): DH forward kinematics,
%    Jacobian singularity/manipulability, own Newton-Euler and Lagrange
%    mass matrix against the toolbox, and the M*qdd + V + G split.
% 2c. Torque and sizing analysis: torque statistics, gravity vs. motion, per shape,
%    path-speed and tool-package sensitivity, motor sizing
%    (torque_analysis), and collision clearance along the path
%    (check_path_collisions). Written to results/torque_sizing (write_torque_sizing_results).
% 3. If Simscape Multibody is available: build/refresh the Simscape model,
%    simulate it with the same motion, and compare torques (compare_torques).
% 4. Integrated design verification (design_verification_analysis): workspace
%    W = f(Q) and task-region coverage, closed-loop computed-torque control
%    with adverse cases, arm-length design study, and the verification
%    matrix requirement -> test -> metric -> PASS/FAIL
%    (verification_matrix, project_requirements). Written to
%    results/design_verification (write_design_verification_results).
% Results are saved in results/. Every torque result is labelled with the
% status of the mass data (PLACEHOLDER / PROVISIONAL / REPORT-READY, see
% params.dynamics in init_robot_params.m). run_all.m runs the tests, this
% script and records the environment in one command.

script_dir = fileparts(mfilename('fullpath'));
addpath(script_dir);
results_dir = fullfile(script_dir, '..', 'results');
simulink_dir = fullfile(script_dir, '..', 'simulink');

project_result = generate_welding_ik();
params = project_result.params;
ik_report = check_ik_result(project_result, params);

% Variables the Simscape model reads (also handy in the workspace).
joint_motion_ts = project_result.joint_motion_ts;
motion = project_result.motion;
time_s = project_result.time_s;
joint_labels = params.robot.joint_labels;

%% Inverse dynamics in MATLAB
mass_props = link_mass_properties(params);
fprintf('\nMass properties: %s, total %.2f kg\n', mass_props.source, ...
    mass_props.total_mass_kg);
torques = compute_joint_torques(project_result.robot, motion);
sizing = check_actuator_sizing(project_result.robot, motion, torques, ...
    params);

%% Course-model checks (DH, Jacobian, Newton-Euler, Lagrange)
model_report = course_analysis(project_result, torques, params);

%% Torque sizing: torque analysis, motor sizing, collision clearance
torque_sizing = torque_analysis(project_result, params);
collision_report = check_path_collisions(motion.q, params);
torque_sizing_tables = write_torque_sizing_results(torque_sizing, collision_report, ...
    params, fullfile(results_dir, 'torque_sizing'));
% The Newton-Euler sizing of the nominal tool package must reproduce
% check_actuator_sizing (inverseDynamics) exactly: same rules, same data.
nominal_sizing = torque_sizing.sizing(torque_sizing.nominal_torch_index);
sizing_diff = max(abs([nominal_sizing.margin_peak - ...
    sizing.joints.MarginPeak', nominal_sizing.margin_rms - ...
    sizing.joints.MarginRMS']));
sizing_consistent = sizing_diff < 1e-6;
fprintf('Torque/sizing analysis vs. check_actuator_sizing: max margin diff %.2e (%s)\n', ...
    sizing_diff, char(string(sizing_consistent)));

%% Simscape inverse dynamics
sim_result = [];
dynamics_report = [];
has_simscape = params.simscape.enabled && ...
    exist('sm_lib', 'file') == 4 && license('test', 'SimMechanics');
if has_simscape
    model_file = fullfile(simulink_dir, [params.simscape.model_name '.slx']);
    if simscape_model_is_stale(model_file, script_dir)
        model_file = build_simscape_model(params, simulink_dir);
    end
    sim_result = run_simscape_dynamics(project_result, model_file);
    dynamics_report = compare_torques(torques, sim_result, params);
else
    fprintf(['\nSimscape Multibody is not available (or disabled): ' ...
        'skipped the Simscape run.\n']);
end

%% Design verification: workspace, closed-loop control, design loop, verification
dv = design_verification_analysis(project_result, params);
evidence = struct();
evidence.project_result = project_result;
evidence.workspace = dv.workspace;
evidence.model_report = model_report;
evidence.dynamics_report = dynamics_report;
evidence.torque_sizing = torque_sizing;
evidence.collision_report = collision_report;
evidence.control = dv.control;
evidence.control_cases = dv.control_cases;
evidence.design = dv.design;
verification = verification_matrix(evidence, params);
write_design_verification_results(dv, verification, params, ...
    fullfile(results_dir, 'design_verification'), torque_sizing.status);
fprintf('\nVerification matrix (results/design_verification/verification_matrix.csv):\n');
for i = 1:numel(verification)
    value = verification(i).value;
    if strcmp(verification(i).id, 'R16') && ...
            strcmp(verification(i).status, 'NOT RUN')
        value = '(test suites; evaluated afterwards by run_all.m)';
    end
    fprintf('  %-4s %-8s %s\n', verification(i).id, ...
        verification(i).status, value);
end
% Every requirement must pass, except a FAIL accepted as a stated
% limitation (R10) and R7/R16, which need Simscape / run_all.
verification_ok = all(strcmp({verification.status}, 'PASS') | ...
    [verification.accepted] | strcmp({verification.status}, 'NOT RUN'));

%% Torque plots
figure('Name', 'Joint torques', 'Position', [140 80 1100 700]);
for j = 1:numel(joint_labels)
    subplot(4, 2, j);
    plot(time_s, torques.total_N_m(:, j), 'LineWidth', 1.3);
    hold on;
    plot(time_s, torques.gravity_N_m(:, j), '--', 'LineWidth', 1.0);
    if ~isempty(sim_result)
        plot(time_s, sim_result.tau_N_m(:, j), ':', 'LineWidth', 1.6);
    end
    grid on;
    title(joint_labels{j});
    ylabel('N\cdotm');
    if j >= 6
        xlabel('Time [s]');
    end
end
if isempty(sim_result)
    legend_entries = {'Total (MATLAB)', 'Gravity only'};
else
    legend_entries = {'Total (MATLAB)', 'Gravity only', 'Total (Simscape)'};
end
legend(legend_entries, 'Position', [0.6 0.1 0.25 0.1]);
sgtitle(sprintf('Joint torques (mass properties: %s)', mass_props.source));

%% Save results
if ~exist(results_dir, 'dir')
    mkdir(results_dir);
end
save(fullfile(results_dir, 'joint_motion.mat'), 'joint_motion_ts', ...
    'motion', 'time_s', 'joint_labels', 'ik_report');
motion_table = array2table([time_s, motion.q, motion.qd, motion.qdd], ...
    'VariableNames', [{'time_s'}, ...
    strcat(joint_labels, '_q_rad'), ...
    strcat(joint_labels, '_qd_rad_s'), ...
    strcat(joint_labels, '_qdd_rad_s2')]);
writetable(motion_table, fullfile(results_dir, 'joint_motion.csv'));

save(fullfile(results_dir, 'joint_torques.mat'), 'time_s', 'torques', ...
    'sim_result', 'dynamics_report', 'mass_props', 'joint_labels', 'sizing');
writetable(sizing.joints, fullfile(results_dir, 'actuator_sizing.csv'));
save(fullfile(results_dir, 'course_analysis.mat'), 'model_report', ...
    'time_s', 'joint_labels');
writetable(model_report.checks, fullfile(results_dir, ...
    'course_analysis_checks.csv'));
writetable(model_report.peak_terms, fullfile(results_dir, ...
    'torque_terms_peak.csv'));
torque_table = array2table([time_s, torques.total_N_m, ...
    torques.gravity_N_m], 'VariableNames', [{'time_s'}, ...
    strcat(joint_labels, '_tau_N_m'), ...
    strcat(joint_labels, '_tau_gravity_N_m')]);
writetable(torque_table, fullfile(results_dir, 'joint_torques.csv'));

%% Summary
fprintf('\nRun completed: %d samples, %.2f s of motion.\n', ...
    numel(time_s), time_s(end));
fprintf('Peak |torque| per joint [N*m]: %s\n', ...
    mat2str(round(torques.peak_abs_N_m, 2)));
fprintf(['Saved results/joint_motion.*, results/joint_torques.* and ' ...
    'results/course_analysis*.\n']);
if ~ik_report.passed
    warning('run_simulation:ikChecksFailed', ...
        'Some IK checks failed; see the verification table above.');
end
if ~model_report.passed
    warning('run_simulation:courseChecksFailed', ...
        'Some course-model checks failed; see the table above.');
end
if ~collision_report.passed
    warning('run_simulation:collision', ['A collision check failed; see ' ...
        'results/torque_sizing/collision_checks.csv.']);
end
if ~verification_ok
    warning('run_simulation:verification', ['A requirement failed; see ' ...
        'results/design_verification/verification_matrix.csv.']);
end
if ~sizing_consistent
    warning('run_simulation:sizingMismatch', ['torque_analysis and ' ...
        'check_actuator_sizing disagree; check the mass data.']);
end
if ~isempty(dynamics_report) && ~dynamics_report.passed
    warning('run_simulation:dynamicsMismatch', ...
        'Simscape and MATLAB torques disagree; see the comparison table.');
end
fprintf('Torque results status: %s.\n', torque_sizing.status);
if strcmp(mass_props.source, 'placeholder')
    fprintf(['Note: torques use placeholder mass properties. Enter the ' ...
        'CAD values in init_robot_params.m before reporting them.\n']);
end

function stale = simscape_model_is_stale(model_file, matlab_dir)
% Rebuild when the model is missing or older than the files it is
% generated from.
if ~isfile(model_file)
    stale = true;
    return
end
% The mass properties are baked into the model, so the CAD CSV counts too.
sources = {'init_robot_params.m', 'link_mass_properties.m', ...
    'build_simscape_model.m', 'import_cad_mass_properties.m', ...
    fullfile('..', 'CAD', 'mass_properties.csv'), ...
    fullfile('..', 'CAD', 'mass_properties_solidworks_revC.csv')};
model_info = dir(model_file);
stale = false;
for i = 1:numel(sources)
    info = dir(fullfile(matlab_dir, sources{i}));
    stale = stale || isempty(info) || info.datenum > model_info.datenum;
end
end
