function out = write_torque_sizing_results(ta, coll, params, out_dir, make_plots)
%WRITE_TORQUE_SIZING_RESULTS Tables, CSV files, figures and summary of the torque and sizing analysis.
%   out = WRITE_TORQUE_SIZING_RESULTS(ta, coll, params, out_dir) takes the outputs
%   of torque_analysis.m and check_path_collisions.m, prints the tables,
%   and writes into out_dir (normally results/torque_sizing):
%     SUMMARY.txt                   status banner and the key numbers
%     torque_summary.csv            per joint: peak/RMS, M qdd / V / G split
%     torque_by_shape.csv           per shape (plus, circle, star, air)
%     torque_speed_sensitivity.csv  path speed x0.5 / x1 / x2
%     torque_torch_sensitivity.csv  tool-package cases
%     motor_sizing.csv              selected FHA-C actuators, every tool case
%     collision_clearance.csv       smallest clearance of every solid
%     collision_checks.csv          pass/fail
%     torque_sizing.mat            ta, coll and the tables
%     fig_torque_split.png, fig_shape_utilisation.png,
%     fig_speed_sensitivity.png, fig_torch_sensitivity.png
%   out holds the tables. make_plots (default true) = false skips the
%   figures. The status of the mass data (PLACEHOLDER, PROVISIONAL =
%   reference CAD not yet confirmed, or REPORT-READY) is printed at the top
%   of SUMMARY.txt, in the 'Status' column of every torque table and in
%   every figure title. Requires MATLAB tables (not available in Octave).

if nargin < 5 || isempty(make_plots)
    make_plots = true;
end
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end
labels = ta.joint_labels(:);
nj = numel(labels);
act = params.dynamics.actuator;
status = ta.status;
factors = ta.speed.factors;
S = numel(factors);
nom = ta.nominal;

%% Per joint, nominal path and tool package
out.summary = table(repmat({status}, nj, 1), labels, act.model(:), ...
    nom.peak_N_m', nom.rms_N_m', nom.t_peak_s', nom.peak_gravity_N_m', ...
    nom.rms_gravity_N_m', nom.peak_inertial_N_m', nom.peak_velocity_N_m', ...
    nom.peak_dynamic_N_m', nom.rms_dynamic_N_m', ...
    nom.dynamic_share_at_peak', nom.peak_actuator_N_m', ...
    nom.rms_actuator_N_m', 'VariableNames', {'Status', 'Joint', ...
    'Actuator', 'Peak_N_m', 'RMS_N_m', 'TimeOfPeak_s', ...
    'PeakGravity_N_m', 'RMSGravity_N_m', 'PeakInertial_Mqdd_N_m', ...
    'PeakVelocity_V_N_m', 'PeakDynamic_N_m', 'RMSDynamic_N_m', ...
    'DynamicShareAtPeak', 'PeakActuator_N_m', 'RMSActuator_N_m'});

%% Per shape
sh = ta.shapes;
ns = numel(sh.names);
rows = cell(ns*nj, 9);
r = 0;
for i = 1:ns
    for j = 1:nj
        r = r + 1;
        rows(r, :) = {status, sh.names{i}, sh.duration_s(i), labels{j}, ...
            sh.peak_N_m(i, j), sh.rms_N_m(i, j), ...
            sh.peak_dynamic_N_m(i, j), sh.peak_actuator_N_m(i, j), ...
            sh.peak_speed_rad_s(i, j)};
    end
end
out.by_shape = cell2table(rows, 'VariableNames', {'Status', 'Shape', ...
    'Duration_s', 'Joint', 'Peak_N_m', 'RMS_N_m', 'PeakDynamic_N_m', ...
    'PeakActuator_N_m', 'PeakSpeed_rad_s'});

%% Path speed
f1 = find(factors == 1, 1);
rows = cell(S*nj, 10);
r = 0;
for f = 1:S
    for j = 1:nj
        r = r + 1;
        rows(r, :) = {status, factors(f), ta.speed.duration_s(f), ...
            labels{j}, ta.speed.peak_N_m(f, j), ta.speed.rms_N_m(f, j), ...
            ta.speed.peak_actuator_N_m(f, j), ...
            ta.speed.rms_actuator_N_m(f, j), ...
            ta.speed.peak_speed_rpm(f, j), ...
            ta.speed.peak_N_m(f, j) / ta.speed.peak_N_m(f1, j)};
    end
end
out.speed = cell2table(rows, 'VariableNames', {'Status', 'SpeedFactor', ...
    'PathDuration_s', 'Joint', 'Peak_N_m', 'RMS_N_m', ...
    'PeakActuator_N_m', 'RMSActuator_N_m', 'PeakSpeed_rpm', ...
    'PeakRatioToNominal'});

%% Tool-package cases
C = numel(ta.torch);
rows = cell(C*nj, 11);
r = 0;
for c = 1:C
    e = ta.torch(c);
    for j = 1:nj
        r = r + 1;
        rows(r, :) = {status, e.name, e.tool_mass_kg, e.link7_com_m(3), ...
            e.total_mass_kg, labels{j}, e.peak_N_m(f1, j), ...
            e.rms_N_m(f1, j), max(e.peak_actuator_N_m(:, j)), ...
            e.static_worst_N_m(j), e.peak_N_m(f1, j) / ...
            ta.torch(ta.nominal_torch_index).peak_N_m(f1, j)};
    end
end
out.torch = cell2table(rows, 'VariableNames', {'Status', 'ToolCase', ...
    'ToolMass_kg', 'Link7CoMz_m', 'MovingMass_kg', 'Joint', ...
    'Peak_x1_N_m', 'RMS_x1_N_m', 'PeakActuator_allSpeeds_N_m', ...
    'StaticWorst_N_m', 'PeakRatioToNominal'});

%% Motor sizing
rows = cell(C*nj, 16);
r = 0;
for c = 1:C
    z = ta.sizing(c);
    for j = 1:nj
        r = r + 1;
        rows(r, :) = {status, z.name, labels{j}, act.model{j}, ...
            z.path_peak_N_m(j), z.static_worst_N_m(j), z.path_rms_N_m(j), ...
            act.max_torque_N_m(j), act.cont_torque_N_m(j), ...
            z.margin_peak(j), z.margin_rms(j), ...
            ta.sizing_peak_speed_rpm(j), act.max_speed_rpm(j), ...
            z.margin_speed(j), ta.safety_factor, z.passed(j)};
    end
end
out.sizing = cell2table(rows, 'VariableNames', {'Status', 'ToolCase', ...
    'Joint', 'Actuator', 'PathPeak_N_m', 'StaticWorst_N_m', ...
    'PathRMS_N_m', 'MaxTorque_N_m', 'ContTorque_N_m', 'MarginPeak', ...
    'MarginRMS', 'PeakSpeed_rpm', 'MaxSpeed_rpm', 'MarginSpeed', ...
    'SafetyFactor', 'Passed'});

%% Collisions
P = numel(coll.primitive_names);
O = numel(coll.obstacle_names);
clear_mm = 1e3 * coll.min_clearance_m;
t_min = nan(P, O);
t_min(coll.min_index > 0) = ta.time_s(coll.min_index(coll.min_index > 0));
out.collision = [table(coll.primitive_names, coll.primitive_link, ...
    coll.is_torch, 'VariableNames', {'Solid', 'Link', 'IsTorch'}), ...
    array2table(clear_mm, 'VariableNames', ...
    strcat('Clearance_', coll.obstacle_names, '_mm')), ...
    array2table(t_min, 'VariableNames', ...
    strcat('TimeOfMin_', coll.obstacle_names, '_s'))];
ck = coll.checks;
out.collision_checks = table({ck.name}', 1e3*[ck.value_m]', ...
    1e3*[ck.limit_m]', {ck.where}', [ck.passed]', 'VariableNames', ...
    {'Check', 'Value_mm', 'Limit_mm', 'Where', 'Passed'});

%% Print
banner = status_banner(ta, params);
fprintf('\n=== Torque and sizing analysis ===\n%s\n', banner);
fprintf('\nPer joint, nominal path and tool package [N*m]:\n');
disp(out.summary(:, 2:end));
fprintf('Peak link torque per shape [N*m] (rows: %s):\n', ...
    strjoin(sh.names, ', '));
disp(array2table(sh.peak_N_m, 'VariableNames', labels', ...
    'RowNames', sh.names));
fprintf('Peak link torque per path-speed factor [N*m]:\n');
disp(array2table(ta.speed.peak_N_m, 'VariableNames', labels', ...
    'RowNames', cellstr(compose('x%.2g', factors))));
fprintf('Peak actuator torque (all speeds) per tool case [N*m]:\n');
pk = zeros(C, nj);
for c = 1:C
    pk(c, :) = max(ta.torch(c).peak_actuator_N_m, [], 1);
end
disp(array2table(pk, 'VariableNames', labels', 'RowNames', ...
    {ta.torch.name}));
fprintf('Motor sizing, nominal tool package:\n');
nom_rows = strcmp(out.sizing.ToolCase, ...
    ta.torch(ta.nominal_torch_index).name);
disp(out.sizing(nom_rows, 3:end));
for c = 1:C
    fprintf('  %-20s all actuators pass: %s\n', ta.sizing(c).name, ...
        yesno(ta.sizing(c).all_passed));
end
fprintf('\nCollision checks (%d poses):\n', coll.samples_checked);
disp(out.collision_checks);

%% Write files
writetable(out.summary, fullfile(out_dir, 'torque_summary.csv'));
writetable(out.by_shape, fullfile(out_dir, 'torque_by_shape.csv'));
writetable(out.speed, fullfile(out_dir, 'torque_speed_sensitivity.csv'));
writetable(out.torch, fullfile(out_dir, 'torque_torch_sensitivity.csv'));
writetable(out.sizing, fullfile(out_dir, 'motor_sizing.csv'));
writetable(out.collision, fullfile(out_dir, 'collision_clearance.csv'));
writetable(out.collision_checks, fullfile(out_dir, 'collision_checks.csv'));
torque_sizing = out; %#ok<NASGU>
save(fullfile(out_dir, 'torque_sizing.mat'), 'ta', 'coll', 'torque_sizing');
write_summary(fullfile(out_dir, 'SUMMARY.txt'), banner, ta, coll, params);

if make_plots
    plot_results(ta, params, out_dir);
end
fprintf('Torque and sizing results written to %s\n', out_dir);
end

function txt = status_banner(ta, params)
switch ta.status
    case 'PLACEHOLDER'
        why = 'placeholder link masses: NOT report results';
    case 'PROVISIONAL'
        why = sprintf(['CAD rev. %s; set params.dynamics.cad.report_ready ' ...
            '= true once the SolidWorks values are confirmed'], ...
            params.dynamics.cad.revision);
    otherwise
        why = sprintf('CAD rev. %s, confirmed', params.dynamics.cad.revision);
end
txt = sprintf(['STATUS: %s (%s)\nMass data: %s, moving mass %.2f kg ' ...
    '(nominal tool package %.2f kg). Model TCP 0.15 m beyond J7; the ' ...
    'real tool (~0.45 m) is a stated limitation.'], ta.status, why, ...
    ta.mass_source, ta.nominal.total_mass_kg, ...
    ta.torch(ta.nominal_torch_index).tool_mass_kg);
end

function s = yesno(b)
if b
    s = 'yes';
else
    s = 'NO';
end
end

function write_summary(file, banner, ta, coll, params)
fid = fopen(file, 'w');
cleaner = onCleanup(@() fclose(fid));
fprintf(fid, 'Torque and sizing analysis, %s\n%s\n\n', ...
    char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')), banner);
labels = ta.joint_labels;
nom = ta.nominal;
fprintf(fid, ['Nominal path (%.2f s), nominal tool package. Link torque ' ...
    '[N*m]; actuator = link + rotor inertia.\n'], ta.time_s(end));
fprintf(fid, '%-14s %8s %8s %9s %9s %8s %8s\n', 'Joint', 'Peak', 'RMS', ...
    'PeakGrav', 'PeakDyn', 'ActPeak', 'ActRMS');
for j = 1:numel(labels)
    fprintf(fid, '%-14s %8.2f %8.2f %9.2f %9.2f %8.2f %8.2f\n', ...
        labels{j}, nom.peak_N_m(j), nom.rms_N_m(j), ...
        nom.peak_gravity_N_m(j), nom.peak_dynamic_N_m(j), ...
        nom.peak_actuator_N_m(j), nom.rms_actuator_N_m(j));
end
fprintf(fid, '\nPeak link torque per path speed factor [N*m]:\n');
for f = 1:numel(ta.speed.factors)
    fprintf(fid, '  x%-4.2g %s\n', ta.speed.factors(f), ...
        sprintf('%8.2f', ta.speed.peak_N_m(f, :)));
end
fprintf(fid, '\nTool-package cases (peak actuator torque, all speeds):\n');
for c = 1:numel(ta.torch)
    e = ta.torch(c);
    fprintf(fid, '  %-18s %5.2f kg  %s  sizing passed: %s\n', e.name, ...
        e.tool_mass_kg, sprintf('%8.2f', max(e.peak_actuator_N_m, [], 1)), ...
        yesno(ta.sizing(c).all_passed));
end
fprintf(fid, '\nMotor sizing, nominal tool package (safety factor %.2g):\n', ...
    ta.safety_factor);
z = ta.sizing(ta.nominal_torch_index);
a = params.dynamics.actuator;
for j = 1:numel(labels)
    fprintf(fid, ['  %-14s %-26s margin peak %5.2f  RMS %5.2f  speed ' ...
        '%5.2f  %s\n'], labels{j}, a.model{j}, z.margin_peak(j), ...
        z.margin_rms(j), z.margin_speed(j), yesno(z.passed(j)));
end
fprintf(fid, '\nCollision checks (%d poses):\n', coll.samples_checked);
for i = 1:numel(coll.checks)
    k = coll.checks(i);
    fprintf(fid, '  %-62s %7.1f mm (limit %.1f) %s  [%s]\n', k.name, ...
        1e3*k.value_m, 1e3*k.limit_m, yesno(k.passed), k.where);
end
fprintf(fid, '\nTables: %s\n', strjoin({'torque_summary.csv', ...
    'torque_by_shape.csv', 'torque_speed_sensitivity.csv', ...
    'torque_torch_sensitivity.csv', 'motor_sizing.csv', ...
    'collision_clearance.csv', 'collision_checks.csv'}, ', '));
clear cleaner
end

function plot_results(ta, params, out_dir)
labels = ta.joint_labels;
nj = numel(labels);
t = ta.time_s;
nom = ta.nominal;
tag = sprintf(' [%s]', ta.status);
shape_names = ta.shapes.names;
shape_colors = [0.85 0.92 1.00; 1.00 0.90 0.80; 0.88 0.97 0.86; ...
    1 1 1];

% 1. Torque split per joint over time, shapes shaded.
fig = figure('Name', 'Torque sizing: torque split', 'Position', [60 60 1200 820]);
for j = 1:nj
    ax = subplot(4, 2, j);
    hold(ax, 'on');
    y = [nom.link_N_m(:, j); nom.gravity_N_m(:, j); nom.dynamic_N_m(:, j)];
    yl = [min(y), max(y)] + [-1 1] * 0.05 * max(max(y) - min(y), 1e-3);
    shade_shapes(ax, t, ta.shapes.labels, shape_names, shape_colors, yl);
    plot(ax, t, nom.link_N_m(:, j), 'k', 'LineWidth', 1.3);
    plot(ax, t, nom.gravity_N_m(:, j), '--', 'LineWidth', 1.0);
    plot(ax, t, nom.dynamic_N_m(:, j), ':', 'LineWidth', 1.3);
    ylim(ax, yl);
    grid(ax, 'on');
    title(ax, labels{j});
    ylabel(ax, 'N\cdotm');
    if j >= 6
        xlabel(ax, 'Time [s]');
    end
end
subplot(4, 2, 8);
axis off;
text(0.05, 0.75, {'solid: total  tau = M*qdd + V + G', ...
    'dashed: gravity  G(q)', 'dotted: motion  M*qdd + V', ...
    'shading: plus (blue), circle (orange), star (green)'}, ...
    'FontSize', 9, 'Interpreter', 'none');
sgtitle(['Joint torques, gravity vs. motion' tag]);
save_fig(fig, out_dir, 'fig_torque_split.png');

% 2. Utilisation per shape: peak actuator torque / max torque.
max_t = params.dynamics.actuator.max_torque_N_m(:)';
fig = figure('Name', 'Torque sizing: per shape', 'Position', [80 80 900 420]);
bar(categorical(labels, labels), (ta.shapes.peak_actuator_N_m ./ max_t)');
hold on;
yline(1/ta.safety_factor, 'r--', sprintf('1/SF = %.2f', ...
    1/ta.safety_factor));
ylabel('Peak actuator torque / max torque');
legend([shape_names, {'limit'}], 'Location', 'northeast');
grid on;
title(['Peak torque per shape, nominal speed' tag]);
save_fig(fig, out_dir, 'fig_shape_utilisation.png');

% 3. Speed sensitivity.
fig = figure('Name', 'Torque sizing: path speed', 'Position', [100 100 900 420]);
f1 = find(ta.speed.factors == 1, 1);
plot(ta.speed.factors, ta.speed.peak_N_m ./ ta.speed.peak_N_m(f1, :), ...
    '-o', 'LineWidth', 1.2);
grid on;
xlabel('Path speed factor s  (qd -> s*qd, qdd -> s^2*qdd)', ...
    'Interpreter', 'none');
ylabel('Peak link torque / nominal');
legend(labels, 'Location', 'northwest');
title(['Sensitivity to path speed' tag]);
save_fig(fig, out_dir, 'fig_speed_sensitivity.png');

% 4. Tool-package cases.
C = numel(ta.torch);
util = zeros(C, nj);
for c = 1:C
    util(c, :) = max(max(ta.torch(c).peak_actuator_N_m, [], 1), ...
        ta.torch(c).static_worst_N_m) ./ max_t;
end
fig = figure('Name', 'Torque sizing: tool package', 'Position', [120 120 900 420]);
bar(categorical(labels, labels), util');
hold on;
yline(1/ta.safety_factor, 'r--', sprintf('1/SF = %.2f', ...
    1/ta.safety_factor));
ylabel('max(path peak, static worst) / max torque');
legend([strrep({ta.torch.name}, '_', '\_'), {'limit'}], ...
    'Location', 'northeast');
grid on;
title(['Sensitivity to the tool package (all speed factors)' tag]);
save_fig(fig, out_dir, 'fig_torch_sensitivity.png');
end

function shade_shapes(ax, t, seg_labels, names, colors, yl)
seg_labels = cellstr(seg_labels);
for i = 1:numel(names)
    if strcmp(names{i}, 'air')
        continue
    end
    in = strcmp(seg_labels, names{i});
    d = diff([0; in(:); 0]);
    starts = find(d == 1);
    stops = find(d == -1) - 1;
    for k = 1:numel(starts)
        x0 = t(starts(k));
        x1 = t(stops(k));
        patch(ax, [x0 x1 x1 x0], [yl(1) yl(1) yl(2) yl(2)], colors(i, :), ...
            'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
end
end

function save_fig(fig, out_dir, name)
try
    exportgraphics(fig, fullfile(out_dir, name), 'Resolution', 150);
catch err
    warning('write_torque_sizing_results:figure', 'Could not save %s: %s', ...
        name, err.message);
end
end
