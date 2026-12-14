function files = export_report_figures(out_dir)
%EXPORT_REPORT_FIGURES Export every MATLAB/Simulink figure of the report.
%   files = EXPORT_REPORT_FIGURES() reads the saved results of the last
%   run_all.m / run_simulation.m run (nothing is simulated again) and writes
%   the report figures to results/report_figures/ as
%       figNN_<name>.png   300 dpi raster, for the report and slides
%       figNN_<name>.pdf   vector copy (where MATLAB can make one)
%   plus INDEX.txt, which maps each file to its placeholder in the report.
%   EXPORT_REPORT_FIGURES(out_dir) writes to another folder.
%
%   Usage, from the repository root after run('run_all.m'):
%       addpath('matlab'); export_report_figures
%
%   Inputs read: results/joint_motion.mat, results/joint_torques.mat,
%   results/course_analysis.mat, results/torque_sizing/torque_sizing.mat and
%   simulink/welding_robot.slx. Figures 2-4 (SolidWorks) and 10 (Mechanics
%   Explorer) are screenshots and are not produced here.

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
res = fullfile(root, 'results');
if nargin < 1 || isempty(out_dir)
    out_dir = fullfile(res, 'report_figures');
end
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end
addpath(here);
params = init_robot_params();

needed = {'joint_motion.mat', 'joint_torques.mat', 'course_analysis.mat', ...
    fullfile('torque_sizing', 'torque_sizing.mat')};
for i = 1:numel(needed)
    if ~isfile(fullfile(res, needed{i}))
        error('export_report_figures:missing', ...
            'Missing results/%s. Run run(''run_all.m'') first.', ...
            strrep(needed{i}, '\', '/'));
    end
end
JM = load(fullfile(res, 'joint_motion.mat'), 'motion', 'time_s', ...
    'joint_labels');
JT = load(fullfile(res, 'joint_torques.mat'), 'torques', 'sim_result', ...
    'mass_props');
CA = load(fullfile(res, 'course_analysis.mat'), 'model_report');
TS = load(fullfile(res, 'torque_sizing', 'torque_sizing.mat'), 'ta', 'coll');

if ~strcmp(TS.ta.status, 'REPORT-READY')
    warning('export_report_figures:status', ...
        ['The saved results are %s, not REPORT-READY. Do not put these ' ...
        'figures in the report.'], TS.ta.status);
end

t = JM.time_s(:);
q = JM.motion.q;
labels = JM.joint_labels;
nj = numel(labels);
names = cell(0, 1);
captions = cell(0, 1);
files = cell(0, 1);

%% Figure 1: kinematic chain with joint frames (zero pose and a weld pose)
robot = build_welding_robot(params);
seg = cellstr(TS.ta.shapes.labels(:));
k_circle = find(strcmp(seg, 'circle'));
if isempty(k_circle)
    k_weld = round(numel(t) / 2);
else
    k_weld = k_circle(round(numel(k_circle) / 2));   % middle of the circle
end
fig = new_fig(17, 9);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
poses = {zeros(1, nj), q(k_weld, :)};
titles = {'Zero pose (all q_i = 0)', sprintf('Weld pose (t = %.1f s)', ...
    t(k_weld))};
for p = 1:2
    ax = nexttile(tl);
    show(robot, poses{p}, 'Parent', ax, 'Frames', 'on', ...
        'Visuals', 'off', 'PreservePlot', false);
    title(ax, titles{p}, 'FontWeight', 'normal');
    view(ax, 135, 20);
    axis(ax, 'equal');
    % Same box in both panels, wide enough that the tick labels do not
    % overlap in the vertical zero pose.
    xlim(ax, [-0.15 0.60]);
    ylim(ax, [-0.30 0.30]);
    zlim(ax, [0 1.25]);
    set(ax, 'XTick', 0:0.2:0.6, 'YTick', -0.2:0.2:0.2, 'ZTick', 0:0.25:1.25);
    grid(ax, 'on');
    xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
end
add('fig01_kinematic_chain', ...
    'Fig. 1 base: rigidBodyTree with joint frames; annotate DH parameters');

%% Figure 5: TCP path over the workpiece
T = forward_kinematics_tip(q, params);
p_tcp = squeeze(T(1:3, 4, :))';
shape_list = {'plus', 'circle', 'star'};
colours = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19];
c = params.environment.workpiece_center_m;
s = params.environment.workpiece_size_m;
plate_x = c(1) + s(1) / 2 * [-1 1 1 -1];
plate_y = c(2) + s(2) / 2 * [-1 -1 1 1];
fig = new_fig(17, 9);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for v = 1:2
    ax = nexttile(tl);
    hold(ax, 'on');
    patch(ax, plate_x, plate_y, c(3) * ones(1, 4) - 1e-4, ...
        [0.92 0.92 0.92], 'EdgeColor', [0.6 0.6 0.6], ...
        'HandleVisibility', 'off');
    air = strcmp(seg, 'air');
    pa = p_tcp;
    pa(~air, :) = NaN;
    plot3(ax, pa(:, 1), pa(:, 2), pa(:, 3), '--', 'Color', [0.5 0.5 0.5], ...
        'LineWidth', 0.8);
    for k = 1:numel(shape_list)
        ps = p_tcp;
        ps(~strcmp(seg, shape_list{k}), :) = NaN;
        plot3(ax, ps(:, 1), ps(:, 2), ps(:, 3), '-', ...
            'Color', colours(k, :), 'LineWidth', 1.8);
    end
    grid(ax, 'on');
    axis(ax, 'equal');
    xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
    if v == 1
        view(ax, 35, 30);
        title(ax, 'TCP path, 3-D view', 'FontWeight', 'normal');
        % Legend in its own tile above both panels, so it is never clipped.
        lgd = legend(ax, [{'lift / transit / plunge'}, shape_list], ...
            'Orientation', 'horizontal');
        lgd.Layout.Tile = 'north';
    else
        view(ax, 0, 90);
        title(ax, 'Top view (plate shaded)', 'FontWeight', 'normal');
    end
end
add('fig05_tcp_path', 'Fig. 5: commanded TCP path over the workpiece');

%% Figure 6: joint angles and the range used vs. the joint limits
qdeg = rad2deg(q);
lim = params.robot.joint_limits_deg;
fig = new_fig(17, 20);
for j = 1:nj
    ax = subplot(4, 2, j);
    plot(ax, t, qdeg(:, j), 'LineWidth', 1.1);
    grid(ax, 'on');
    title(ax, sprintf('%s (limits %g to %g deg)', labels{j}, lim(j, 1), ...
        lim(j, 2)), 'Interpreter', 'none', 'FontWeight', 'normal');
    ylabel(ax, 'q [deg]');
    if j >= 6
        xlabel(ax, 'Time [s]');
    end
end
ax = subplot(4, 2, 8);
hold(ax, 'on');
for j = 1:nj
    y = nj + 1 - j;
    plot(ax, lim(j, :), [y y], '-', 'Color', [0.8 0.8 0.8], 'LineWidth', 6);
    plot(ax, [min(qdeg(:, j)) max(qdeg(:, j))], [y y], '-', ...
        'Color', [0.00 0.45 0.74], 'LineWidth', 6);
end
set(ax, 'YTick', 1:nj, 'YTickLabel', labels(end:-1:1), ...
    'TickLabelInterpreter', 'none');
xlabel(ax, 'Joint angle [deg]');
title(ax, 'Range used (blue) within limits (grey)', 'FontWeight', 'normal');
xlim(ax, [-185 185]);
grid(ax, 'on');
add('fig06_joint_angles', 'Fig. 6: joint angles and range used vs. limits');

%% Figure 7: joint velocities and accelerations
fig = new_fig(17, 12);
ax = subplot(2, 1, 1);
plot(ax, t, rad2deg(JM.motion.qd), 'LineWidth', 1.0);
grid(ax, 'on');
ylabel(ax, 'q'' [deg/s]');
title(ax, 'Joint velocities (smoothed)', 'FontWeight', 'normal');
legend(ax, labels, 'Location', 'eastoutside', 'Interpreter', 'none');
ax = subplot(2, 1, 2);
plot(ax, t, rad2deg(JM.motion.qdd), 'LineWidth', 1.0);
grid(ax, 'on');
xlabel(ax, 'Time [s]');
ylabel(ax, 'q'''' [deg/s^2]');
title(ax, 'Joint accelerations (smoothed)', 'FontWeight', 'normal');
legend(ax, labels, 'Location', 'eastoutside', 'Interpreter', 'none');
add('fig07_joint_rates', 'Fig. 7: joint velocities and accelerations');

%% Figure 8: Jacobian measures along the path
jac = CA.model_report.jacobian;
fig = new_fig(17, 15);
ax = subplot(3, 1, 1);
plot(ax, t, jac.sigma_min, 'LineWidth', 1.2);
hold(ax, 'on');
yline(ax, params.checks.min_sigma_warn, '--r', 'warning level');
grid(ax, 'on');
ylabel(ax, '\sigma_{min}(J)');
title(ax, 'Distance to singularity', 'FontWeight', 'normal');
ax = subplot(3, 1, 2);
plot(ax, t, jac.manipulability, 'LineWidth', 1.2);
hold(ax, 'on');
plot(ax, t, jac.manip_position, 'LineWidth', 1.2);
grid(ax, 'on');
ylabel(ax, 'w');
legend(ax, 'w = \surd det(J J^T)', 'w_v (linear part) [m^3]', ...
    'Location', 'best');
title(ax, 'Yoshikawa manipulability', 'FontWeight', 'normal');
ax = subplot(3, 1, 3);
yyaxis(ax, 'left');
plot(ax, t, jac.elbow_sin, 'LineWidth', 1.2);
ylabel(ax, '|sin q_3|');
yyaxis(ax, 'right');
plot(ax, t, jac.wrist_align_deg, 'LineWidth', 1.2);
ylabel(ax, 'J4-J7 angle [deg]');
grid(ax, 'on');
xlabel(ax, 'Time [s]');
title(ax, 'Elbow stretch (0 = boundary singularity) and wrist alignment', ...
    'FontWeight', 'normal');
add('fig08_jacobian_measures', 'Fig. 8: Jacobian measures along the path');

%% Figure 8b: closed-form IK, redundancy (q4 self-motion) and existence
if isfield(CA.model_report, 'inverse_kinematics')
    ik4 = CA.model_report.inverse_kinematics;
    t_sub = t(ik4.sample_idx);
    fig = new_fig(17, 12);
    ax = subplot(2, 1, 1);
    fill(ax, [t_sub; flipud(t_sub)], rad2deg([ik4.q4_interval_rad(:, 1); ...
        flipud(ik4.q4_interval_rad(:, 2))]), [0.82 0.88 0.97], ...
        'EdgeColor', 'none');
    hold(ax, 'on');
    plot(ax, t, rad2deg(q(:, 4)), 'k', 'LineWidth', 1.3);
    yline(ax, params.robot.joint_limits_deg(4, :), ':', 'Color', [0.4 0.4 0.4]);
    grid(ax, 'on');
    ylim(ax, [-190 190]);
    ylabel(ax, 'q_4 [deg]');
    legend(ax, 'q_4 range with all joints inside the limits', ...
        'q_4 of the numerical IK', 'q_4 joint limits', ...
        'Location', 'southoutside', 'Orientation', 'horizontal');
    title(ax, sprintf(['Self-motion at a fixed torch pose ' ...
        '(range >= %.0f deg on every sampled pose)'], ...
        rad2deg(ik4.min_q4_range_rad)), 'FontWeight', 'normal');
    ax = subplot(2, 1, 2);
    plot(ax, t, ik4.cos_q3, 'LineWidth', 1.2);
    hold(ax, 'on');
    yline(ax, [-1 1], '--r');
    grid(ax, 'on');
    ylim(ax, [-1.1 1.1]);
    xlabel(ax, 'Time [s]');
    ylabel(ax, 'c_3 = cos q_3');
    legend(ax, 'c_3 from the wrist centre', '|c_3| = 1 (reach limit)', ...
        'Location', 'southoutside', 'Orientation', 'horizontal');
    n_lo = min(ik4.num_in_limits);
    n_hi = max(ik4.num_in_limits);
    if n_lo == n_hi
        n_txt = sprintf('%d of 8', n_lo);
    else
        n_txt = sprintf('%d-%d of 8', n_lo, n_hi);
    end
    title(ax, sprintf(['Existence: |cos q_3| < 1 on every sample ' ...
        '(%s branches inside the limits)'], n_txt), 'FontWeight', 'normal');
    add('fig08b_closed_form_ik', ...
        'Fig. 8b: closed-form IK, q4 self-motion range and existence');
else
    warning('export_report_figures:noIK', ['results/course_analysis.mat ' ...
        'has no closed-form IK data; re-run run_all.m for Fig. 8b.']);
end

%% Figure 9: Simulink / Simscape block diagram
model = params.simscape.model_name;
model_file = fullfile(root, 'simulink', [model '.slx']);
if isfile(model_file) && license('test', 'Simulink')
    was_loaded = bdIsLoaded(model);
    try
        load_system(model_file);
        base = fullfile(out_dir, 'fig09_simscape_block_diagram');
        print(['-s' model], '-dpng', '-r300', [base '.png']);
        try
            print(['-s' model], '-dpdf', [base '.pdf']);
        catch
        end
        names{end+1, 1} = 'fig09_simscape_block_diagram';
        captions{end+1, 1} = 'Fig. 9: generated Simscape block diagram';
        files{end+1, 1} = [base '.png'];
    catch err
        warning('export_report_figures:simulink', ...
            'Could not print the block diagram: %s', err.message);
    end
    if ~was_loaded && bdIsLoaded(model)
        close_system(model, 0);
    end
else
    warning('export_report_figures:simulink', ...
        'Simulink model or license not found: figure 9 skipped.');
end

%% Figure 11: joint torques, MATLAB total vs. gravity vs. Simscape
tq = JT.torques;
sim_ok = isfield(JT, 'sim_result') && ~isempty(JT.sim_result);
fig = new_fig(17, 20);
for j = 1:nj
    ax = subplot(4, 2, j);
    plot(ax, t, tq.total_N_m(:, j), 'LineWidth', 1.3);
    hold(ax, 'on');
    plot(ax, t, tq.gravity_N_m(:, j), '--', 'LineWidth', 1.0);
    if sim_ok
        plot(ax, t, JT.sim_result.tau_N_m(:, j), ':', 'LineWidth', 1.6);
    end
    grid(ax, 'on');
    title(ax, labels{j}, 'Interpreter', 'none', 'FontWeight', 'normal');
    ylabel(ax, '\tau [N\cdotm]');
    if j >= 6
        xlabel(ax, 'Time [s]');
    end
end
ax = subplot(4, 2, 8);
axis(ax, 'off');
entries = {'Total, MATLAB inverseDynamics', 'Gravity only, G(q)'};
if sim_ok
    entries{end+1} = 'Total, Simscape Multibody';
end
hold(ax, 'on');
styles = {'-', '--', ':'};
h = gobjects(numel(entries), 1);
for k = 1:numel(entries)
    h(k) = plot(ax, NaN, NaN, styles{k}, 'LineWidth', 1.3);
end
legend(ax, h, entries, 'Location', 'west');
add('fig11_joint_torques', ...
    'Fig. 11: joint torques, MATLAB vs. gravity-only vs. Simscape');

%% Figures 12-14: torque and sizing figures, redrawn by write_torque_sizing_results
tmp = tempname;
evalc('write_torque_sizing_results(TS.ta, TS.coll, params, tmp, true);');
sizing_figs = {'Torque sizing: torque split', 'fig12_torque_split', ...
    'Fig. 12: torque split M qdd + V vs. G, shapes shaded'
    'Torque sizing: path speed', 'fig13_speed_sensitivity', ...
    'Fig. 13: sensitivity to path speed'
    'Torque sizing: tool package', 'fig14a_tool_sensitivity', ...
    'Fig. 14a: sensitivity to the tool package'
    'Torque sizing: per shape', 'fig14b_shape_utilisation', ...
    'Fig. 14b: actuator utilisation per shape'};
for k = 1:size(sizing_figs, 1)
    % Newest figure with that name first (groot lists children newest first).
    fig = findobj(groot, 'Type', 'figure', 'Name', sizing_figs{k, 1});
    if isempty(fig)
        warning('export_report_figures:torqueSizingFigure', '%s not found.', ...
            sizing_figs{k, 1});
        continue
    end
    add(sizing_figs{k, 2}, sizing_figs{k, 3}, fig(1));
end
if exist(tmp, 'dir')
    rmdir(tmp, 's');
end

%% Index
fid = fopen(fullfile(out_dir, 'INDEX.txt'), 'w');
fprintf(fid, 'Report figures exported %s (results status: %s)\n', ...
    char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')), TS.ta.status);
fprintf(fid, ['Not produced here: Fig. 2-4 (SolidWorks), Fig. 10 ' ...
    '(Mechanics Explorer).\n\n']);
for k = 1:numel(names)
    fprintf(fid, '%-30s %s\n', [names{k} '.png'], captions{k});
end
fclose(fid);
fprintf('Exported %d report figures to %s\n', numel(files), out_dir);
fprintf('  %s\n', files{:});

    function add(name, caption, f)
        % Export the current (or given) figure as PNG and PDF.
        if nargin < 3
            f = fig;
        end
        base_ = fullfile(out_dir, name);
        exportgraphics(f, [base_ '.png'], 'Resolution', 300);
        try
            exportgraphics(f, [base_ '.pdf'], 'ContentType', 'vector');
        catch err_
            warning('export_report_figures:pdf', ...
                'No vector PDF for %s: %s', name, err_.message);
        end
        names{end+1, 1} = name;
        captions{end+1, 1} = caption;
        files{end+1, 1} = [base_ '.png'];
    end
end

function fig = new_fig(width_cm, height_cm)
%NEW_FIG Figure sized for a 17 cm text width, white, 9 pt fonts.
fig = figure('Units', 'centimeters', 'Position', [2 2 width_cm height_cm], ...
    'Color', 'w');
set(fig, 'DefaultAxesFontSize', 9, 'DefaultTextFontSize', 9, ...
    'DefaultLineLineWidth', 1.1);
end
