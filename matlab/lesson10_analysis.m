function l10 = lesson10_analysis(project_result, params, opts)
%LESSON10_ANALYSIS Integrated design evidence: workspace, control, design.
%   l10 = LESSON10_ANALYSIS(project_result, params) runs the three studies
%   that close the lesson 10 evidence chain (task -> R -> x_d -> models ->
%   performance -> verification) on top of the IK and dynamics results:
%     l10.workspace  workspace_analysis: sampled W = f(Q), task-grid coverage
%                    and manipulability over the plate (requirements R4, R5)
%     l10.control    closed_loop_sim for every params.control.cases entry
%                    (R12-R14), l10.control_cases the case definitions
%     l10.design     design_study: arm-length sweep, feasible set F and
%                    objective Phi (R15)
%   verification_matrix.m then turns these, together with the earlier
%   results, into PASS/FAIL per requirement.
%   opts.quick = true uses fewer samples and a 3x3 sweep (tests).
%   Core MATLAB only.

if nargin < 3
    opts = struct();
end
quick = isfield(opts, 'quick') && opts.quick;
pos = project_result.position_m;
R_torch = project_result.R_torch;
l10.path_position_m = pos;

fprintf('\n--- Lesson 10: workspace evidence ---\n');
t0 = tic;
if quick
    l10.workspace = workspace_analysis(params, pos, R_torch, ...
        struct('num_samples', 2000, 'grid_step_m', 0.05));
else
    l10.workspace = workspace_analysis(params, pos, R_torch);
end
fprintf(['Task grid: %.1f %% of %d points reached with the torch axis; ' ...
    'min sigma %.4f; path reach ratio %.3f (%.0f s)\n'], ...
    100*l10.workspace.coverage, l10.workspace.num_grid_points, ...
    l10.workspace.min_sigma_grid, l10.workspace.max_reach_ratio_path, ...
    toc(t0));

fprintf('\n--- Lesson 10: closed-loop controller cases ---\n');
cases = params.control.cases;
cl_opts = struct();
if quick
    cl_opts.t_end_s = 1.0;
end
for k = 1:numel(cases)
    t0 = tic;
    cl = closed_loop_sim(project_result.motion, project_result.time_s, ...
        params, cases(k), cl_opts);
    m = cl.metrics;
    fprintf(['%-18s RMS %.4f mm, peak %.4f mm, peak shoulder %.1f N*m, ' ...
        'saturated %.1f %%, peak power %.0f W (%.0f s)\n'], cases(k).name, ...
        1e3*m.rms_tcp_error_m, 1e3*m.peak_tcp_error_m, m.peak_tau_N_m(2), ...
        100*max(m.saturated_fraction), m.peak_power_W, toc(t0));
    control(k) = cl; %#ok<AGROW>
end
l10.control = control;
l10.control_cases = cases;

fprintf('\n--- Lesson 10: design study (arm lengths) ---\n');
t0 = tic;
if quick
    l10.design = design_study(params, pos, R_torch, struct( ...
        'path_stride', 10, 'upper_arm_m', [0.30 0.35 0.40], ...
        'forearm_m', [0.30 0.35 0.40]));
else
    l10.design = design_study(params, pos, R_torch);
end
ds = l10.design;
fprintf('%d of %d designs feasible; rev. C Phi = %.3f', ds.num_feasible, ...
    numel(ds.feasible), ds.phi(ds.current_index));
if ~isempty(ds.best_index)
    fprintf('; best feasible Phi = %.3f at upper arm %.3f m, forearm %.3f m', ...
        ds.phi(ds.best_index), ds.data(ds.best_index, 1), ...
        ds.data(ds.best_index, 2));
end
fprintf(' (%.0f s)\n', toc(t0));
end
