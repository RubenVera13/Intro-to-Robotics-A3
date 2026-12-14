function files = write_design_verification_results(dv, vm, params, out_dir, status)
%WRITE_DESIGN_VERIFICATION_RESULTS Tables, figures and summary of the design verification stage.
%   files = WRITE_DESIGN_VERIFICATION_RESULTS(dv, vm, params, out_dir, status) writes
%   to out_dir (normally results/design_verification):
%     verification_matrix.csv / .md   requirement -> test -> metric -> PASS/FAIL
%     controller_cases.csv            closed-loop metrics per case
%     workspace_grid.csv              task-grid IK results
%     design_study.csv                arm-length sweep (x_d, g_i, Phi, F)
%     fig_workspace.png, fig_controller_cases.png, fig_design_study.png
%     SUMMARY.txt
%   status is the mass-data label of the run (torque_analysis status).
%   Pass vm only (dv = []) to rewrite just the matrix files. CSV files are written with fprintf, so
%   this also runs without table support.

if nargin < 5
    status = '';
end
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end
files = {};

%% Verification matrix
rows = cell(numel(vm), 9);
for i = 1:numel(vm)
    rows(i, :) = {vm(i).id, vm(i).category, vm(i).requirement, ...
        vm(i).test, vm(i).metric, vm(i).threshold, vm(i).value, ...
        vm(i).status, vm(i).note};
end
f = fullfile(out_dir, 'verification_matrix.csv');
write_csv(f, {'ID', 'Category', 'Requirement', 'Test', 'Metric', ...
    'Threshold', 'Value', 'Status', 'Note'}, rows);
files{end+1} = f;
f = fullfile(out_dir, 'verification_matrix.md');
fid = fopen(f, 'w');
fprintf(fid, '| ID | Requirement | Test | Metric | Threshold | Value | Status |\n');
fprintf(fid, '|---|---|---|---|---|---|---|\n');
for i = 1:numel(vm)
    fprintf(fid, '| %s | %s | %s | %s | %s | %s | **%s** |\n', vm(i).id, ...
        vm(i).requirement, vm(i).test, vm(i).metric, vm(i).threshold, ...
        vm(i).value, vm(i).status);
end
notes = find(~cellfun(@isempty, {vm.note}));
if ~isempty(notes)
    fprintf(fid, '\n');
    for i = notes
        fprintf(fid, '- %s: %s\n', vm(i).id, vm(i).note);
    end
end
fclose(fid);
files{end+1} = f;

if isempty(dv)
    return
end

%% Controller cases
cases = dv.control_cases;
labels = params.robot.joint_labels;
header = [{'Case', 'Description', 'SpeedFactor', 'PlantTool', ...
    'Force_N', 'NoiseStd_rad', 'LimitMode', 'Requirement', ...
    'RMS_TCP_error_mm', 'Peak_TCP_error_mm', 'Peak_error_under_force_mm', ...
    'Settle_on_s', 'Settle_off_s', 'Max_saturated_pct', 'Peak_power_W', ...
    'Energy_J'}, strcat('PeakTau_', labels, '_N_m')];
rows = cell(numel(cases), numel(header));
for k = 1:numel(cases)
    m = dv.control(k).metrics;
    rows(k, :) = [{cases(k).name, cases(k).description, ...
        cases(k).speed_factor, cases(k).plant_torch_case, ...
        norm(cases(k).force_N), cases(k).noise_std_rad, ...
        cases(k).limit_mode, double(cases(k).requirement), ...
        1e3*m.rms_tcp_error_m, 1e3*m.peak_tcp_error_m, ...
        1e3*m.peak_tcp_error_force_m, m.settle_on_s, m.settle_off_s, ...
        100*max(m.saturated_fraction), m.peak_power_W, m.energy_J}, ...
        num2cell(m.peak_tau_N_m)];
end
f = fullfile(out_dir, 'controller_cases.csv');
write_csv(f, header, rows);
files{end+1} = f;

%% Workspace grid
ws = dv.workspace;
g = ws.grid;
rows = {};
for iz = 1:numel(g.z_m)
    for ix = 1:numel(g.x_m)
        for iy = 1:numel(g.y_m)
            rows(end+1, :) = {g.x_m(ix), g.y_m(iy), g.z_m(iz), ...
                double(g.ok(iy, ix, iz)), g.sigma_min(iy, ix, iz), ...
                g.manipulability(iy, ix, iz), ...
                rad2deg(g.limit_distance_rad(iy, ix, iz))}; %#ok<AGROW>
        end
    end
end
f = fullfile(out_dir, 'workspace_grid.csv');
write_csv(f, {'x_m', 'y_m', 'z_m', 'reached', 'sigma_min', ...
    'manipulability', 'limit_distance_deg'}, rows);
files{end+1} = f;

%% Design study
ds = dv.design;
f = fullfile(out_dir, 'design_study.csv');
write_csv(f, ds.columns, num2cell(ds.data));
files{end+1} = f;

%% Summary
f = fullfile(out_dir, 'SUMMARY.txt');
fid = fopen(f, 'w');
fprintf(fid, 'Integrated design verification evidence, %s\n', ...
    datestr(now, 'yyyy-mm-dd HH:MM'));
if ~isempty(status)
    fprintf(fid, 'Mass-data status: %s\n', status);
end
fprintf(fid, '\nVerification matrix (verification_matrix.csv):\n');
for i = 1:numel(vm)
    fprintf(fid, '  %-4s %-8s %-62s %s\n', vm(i).id, vm(i).status, ...
        vm(i).requirement, vm(i).value);
end
for i = notes
    fprintf(fid, '  note %s: %s\n', vm(i).id, vm(i).note);
end
fprintf(fid, ['\nWorkspace: %d joint samples; task grid %.1f %% of %d ' ...
    'points reached (step %.0f mm, plate top and clearance plane), ' ...
    'min sigma %.4f, path reach ratio %.3f.\n'], size(ws.cloud_m, 1), ...
    100*ws.coverage, ws.num_grid_points, 1e3*params.workspace.grid_step_m, ...
    ws.min_sigma_grid, ws.max_reach_ratio_path);
fprintf(fid, ['\nClosed loop: computed torque + integral, wn = %.0f rad/s ' ...
    '(Kp %.0f, Kd %.0f, Ki %.0f), %.0f Hz control, velocity filter %.0f Hz.\n'], ...
    params.control.wn_rad_s, 3*params.control.wn_rad_s^2, ...
    3*params.control.wn_rad_s, params.control.wn_rad_s^3, ...
    1/params.control.dt_s, params.control.velocity_filter_hz);
fprintf(fid, '  %-18s %9s %9s %9s %9s %8s %9s\n', 'case', 'RMS mm', ...
    'peak mm', 'settle s', 'sat %', 'P_pk W', 'tau2 N*m');
for k = 1:numel(cases)
    m = dv.control(k).metrics;
    settle = max([m.settle_on_s, m.settle_off_s]);
    if isnan(settle)
        settle_txt = '-';
    else
        settle_txt = sprintf('%.3f', settle);
    end
    fprintf(fid, '  %-18s %9.4f %9.4f %9s %9.1f %8.0f %9.1f\n', ...
        cases(k).name, 1e3*m.rms_tcp_error_m, 1e3*m.peak_tcp_error_m, ...
        settle_txt, 100*max(m.saturated_fraction), m.peak_power_W, ...
        m.peak_tau_N_m(2));
end
fprintf(fid, ['\nDesign study: %d of %d arm-length designs feasible; ' ...
    'rev. C (%.3f/%.3f m) Phi = %.3f.'], ds.num_feasible, ...
    numel(ds.feasible), ds.data(ds.current_index, 1), ...
    ds.data(ds.current_index, 2), ds.phi(ds.current_index));
if ~isempty(ds.best_index)
    fprintf(fid, ' Best feasible Phi = %.3f at %.3f/%.3f m.', ...
        ds.phi(ds.best_index), ds.data(ds.best_index, 1), ...
        ds.data(ds.best_index, 2));
end
fprintf(fid, '\n');
fclose(fid);
files{end+1} = f;

%% Figures (a plotting problem must not stop the pipeline)
try
    files{end+1} = plot_workspace(ws, dv, params, out_dir);
    files{end+1} = plot_controller(dv, out_dir);
    files{end+1} = plot_design(ds, params, out_dir);
catch err
    warning('write_design_verification_results:figures', ...
        'Design verification figures not written: %s', err.message);
end
end

%% ------------------------------------------------------------------------
function f = plot_workspace(ws, dv, params, out_dir)
c = params.environment.workpiece_center_m;
sz = params.environment.workpiece_size_m;
path = [];
if isfield(dv, 'path_position_m')
    path = dv.path_position_m;
end
fig = figure('Name', 'Workspace evidence', 'Position', [60 60 1300 420], ...
    'Visible', 'off');
plate_x = c(1) + sz(1)/2 * [-1 1 1 -1 -1];
plate_y = c(2) + sz(2)/2 * [-1 -1 1 1 -1];
subplot(1, 3, 1);
cloud = ws.cloud_m;
side = abs(cloud(:, 2)) < 0.05;
plot(cloud(side, 1), cloud(side, 3), '.', 'Color', [0.7 0.7 0.85], ...
    'MarkerSize', 4);
hold on;
plot(c(1) + sz(1)/2 * [-1 1], c(3) * [1 1], 'k-', 'LineWidth', 3);
if ~isempty(path)
    plot(path(:, 1), path(:, 3), 'r-', 'LineWidth', 1.2);
end
axis equal; grid on;
xlabel('x [m]'); ylabel('z [m]');
title('W = f(Q), slice |y| < 50 mm');
subplot(1, 3, 2);
plot(cloud(:, 1), cloud(:, 2), '.', 'Color', [0.7 0.7 0.85], ...
    'MarkerSize', 3);
hold on;
plot(plate_x, plate_y, 'k-', 'LineWidth', 1.5);
if ~isempty(path)
    plot(path(:, 1), path(:, 2), 'r-', 'LineWidth', 1.2);
end
axis equal; grid on;
xlabel('x [m]'); ylabel('y [m]');
title('W = f(Q), top view, plate and weld path');
subplot(1, 3, 3);
imagesc(ws.grid.x_m, ws.grid.y_m, ws.grid.sigma_min(:, :, 1));
set(gca, 'YDir', 'normal');
axis equal tight;
colorbar;
hold on;
if ~isempty(path)
    on_plate = abs(path(:, 3) - c(3)) < 1e-6;
    plot(path(on_plate, 1), path(on_plate, 2), 'w.', 'MarkerSize', 4);
end
xlabel('x [m]'); ylabel('y [m]');
title(sprintf('\\sigma_{min}(J) on the plate (%.0f %% reached)', ...
    100*ws.coverage));
f = fullfile(out_dir, 'fig_workspace.png');
save_fig(fig, f);
end

function f = plot_controller(dv, out_dir)
cases = dv.control_cases;
fig = figure('Name', 'Closed-loop cases', 'Position', [60 60 1100 700], ...
    'Visible', 'off');
subplot(2, 1, 1);
hold on;
names = {};
for k = 1:numel(cases)
    if ~cases(k).requirement
        continue
    end
    cl = dv.control(k);
    plot(cl.time_s * cl.speed_factor, 1e3 * cl.tcp_error_m, 'LineWidth', 1.0);
    names{end+1} = strrep(cases(k).name, '_', '\_'); %#ok<AGROW>
end
grid on;
set(gca, 'YScale', 'log');
ylabel('TCP error [mm]');
xlabel('Nominal path time [s] (x2 case rescaled)');
legend(names, 'Location', 'eastoutside');
title('Closed-loop TCP tracking error, requirement cases');
subplot(2, 1, 2);
hold on;
for k = 1:numel(cases)
    if ~cases(k).requirement
        continue
    end
    cl = dv.control(k);
    plot(cl.time_s * cl.speed_factor, cl.tau_N_m(:, 2), 'LineWidth', 1.0);
end
grid on;
ylabel('Shoulder torque [N\cdotm]');
xlabel('Nominal path time [s]');
legend(names, 'Location', 'eastoutside');
title('Shoulder actuator torque');
f = fullfile(out_dir, 'fig_controller_cases.png');
save_fig(fig, f);
end

function f = plot_design(ds, params, out_dir)
nu = numel(ds.upper_arm_m);
nf = numel(ds.forearm_m);
phi = reshape(ds.phi, nf, nu);          % rows: forearm, columns: upper arm
feas = reshape(ds.feasible, nf, nu);
fig = figure('Name', 'Design study', 'Position', [60 60 700 520], ...
    'Visible', 'off');
imagesc(ds.upper_arm_m, ds.forearm_m, phi);
set(gca, 'YDir', 'normal');
colorbar;
hold on;
[U, F] = meshgrid(ds.upper_arm_m, ds.forearm_m);
plot(U(~feas), F(~feas), 'kx', 'MarkerSize', 10, 'LineWidth', 1.5);
cur = ds.data(ds.current_index, 1:2);
plot(cur(1), cur(2), 'wo', 'MarkerSize', 14, 'LineWidth', 2);
if ~isempty(ds.best_index)
    best = ds.data(ds.best_index, 1:2);
    plot(best(1), best(2), 'w*', 'MarkerSize', 14, 'LineWidth', 1.5);
end
xlabel('Upper arm length [m]');
ylabel('Forearm length [m]');
title(sprintf(['\\Phi = max actuator utilisation (o rev. C, * best in F, ' ...
    'x infeasible), SF %.1f'], params.dynamics.actuator.safety_factor));
f = fullfile(out_dir, 'fig_design_study.png');
save_fig(fig, f);
end

function save_fig(fig, f)
if exist('exportgraphics') > 0 %#ok<EXIST>
    exportgraphics(fig, f, 'Resolution', 200);
else
    print(fig, f, '-dpng', '-r200');
end
close(fig);
end

function write_csv(f, header, rows)
fid = fopen(f, 'w');
fprintf(fid, '%s\n', strjoin(cellfun(@csv_cell, header, ...
    'UniformOutput', false), ','));
for i = 1:size(rows, 1)
    cells = cellfun(@csv_cell, rows(i, :), 'UniformOutput', false);
    fprintf(fid, '%s\n', strjoin(cells, ','));
end
fclose(fid);
end

function s = csv_cell(v)
if ischar(v) || isstring(v)
    s = char(v);
    if any(s == ',') || any(s == '"')
        s = ['"' strrep(s, '"', '""') '"'];
    end
elseif islogical(v)
    s = sprintf('%d', v);
elseif isempty(v)
    s = '';
else
    s = sprintf('%.6g', v);
end
end
