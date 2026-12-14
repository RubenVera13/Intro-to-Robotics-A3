function vm = verification_matrix(ev, params)
%VERIFICATION_MATRIX Requirement -> test -> metric -> PASS/FAIL (design verification).
%   vm = VERIFICATION_MATRIX(ev, params) closes every requirement of
%   project_requirements(params) with the evidence collected in ev:
%     ev.project_result    generate_welding_ik output (R1-R3)
%     ev.workspace         workspace_analysis output (R4, R5)
%     ev.model_report      course_analysis output (R5, R6)
%     ev.dynamics_report   compare_torques output, [] if Simscape skipped (R7)
%     ev.torque_sizing    torque_analysis output (R8-R10)
%     ev.collision_report  check_path_collisions output (R11)
%     ev.control           struct array of closed_loop_sim outputs, with
%                          ev.control_cases = params.control.cases (R12-R14)
%     ev.design            design_study output (R15)
%     ev.tests             struct with fields names (cell) and passed
%                          (logical), from run_all.m (R16)
%   A missing field gives status 'NOT RUN'. vm is a struct array with the
%   fields of project_requirements plus value, status ('PASS', 'FAIL',
%   'NOT RUN'), note and accepted (true for a FAIL that the team has
%   accepted as a stated limitation; only R10, decision 2026-12-03).
%   Core MATLAB only.

R = project_requirements(params);
c = params.checks;
vm = R;
for i = 1:numel(vm)
    vm(i).value = '';
    vm(i).status = 'NOT RUN';
    vm(i).note = '';
    vm(i).accepted = false;
end

%% R1-R3: trajectory
if has(ev, 'project_result')
    pr = ev.project_result;
    pos = max([pr.position_error_m(:); pr.motion_position_error_m(:)]);
    ori = max([pr.orientation_error_rad(:); ...
        pr.motion_orientation_error_rad(:)]);
    set_row('R1', sprintf('%.4f mm, %.4f deg', 1e3*pos, rad2deg(ori)), ...
        pos <= c.max_position_error_m && ori <= c.max_orientation_error_rad);
    lim = params.robot.joint_limits_rad;
    q = pr.motion.q;
    bad = find(any(q < lim(:, 1)' + c.joint_limit_margin_rad | ...
        q > lim(:, 2)' - c.joint_limit_margin_rad, 1));
    if isempty(bad)
        txt = 'none';
    else
        txt = strjoin(params.robot.joint_labels(bad), ', ');
    end
    dist = min(min(min(q - lim(:, 1)', lim(:, 2)' - q)));
    set_row('R2', sprintf('%s (closest %.1f deg)', txt, rad2deg(dist)), ...
        isempty(bad));
    step = max(max(abs(diff(pr.q_rad, 1, 1))));
    set_row('R3', sprintf('%.3f deg', rad2deg(step)), ...
        step <= c.max_joint_step_rad);
end

%% R4-R5: workspace and dexterity
if has(ev, 'workspace')
    ws = ev.workspace;
    set_row('R4', sprintf('%.3f; %.1f %% of %d points', ...
        ws.max_reach_ratio_path, 100*ws.coverage, ws.num_grid_points), ...
        ws.max_reach_ratio_path <= c.max_reach_ratio && ...
        ws.coverage >= c.min_task_coverage);
end
if has(ev, 'model_report') && has(ev, 'workspace')
    sig_path = min(ev.model_report.jacobian.sigma_min);
    sig_grid = ev.workspace.min_sigma_grid;
    set_row('R5', sprintf('path %.4f, task grid %.4f', sig_path, ...
        sig_grid), min(sig_path, sig_grid) >= c.min_sigma_warn);
end

%% R6-R7: model validity
if has(ev, 'model_report')
    passed = ev.model_report.checks.Passed;
    set_row('R6', sprintf('%d of %d course-model checks pass', nnz(passed), ...
        numel(passed)), all(passed));
end
if has(ev, 'dynamics_report')
    d = ev.dynamics_report;
    set_row('R7', sprintf('max diff %.2e N*m, TCP %.4f mm', ...
        max(d.joints.MaxDiff_N_m), 1e3*d.max_tcp_error_m), d.passed);
elseif isfield(ev, 'dynamics_report')
    row = find_row('R7');
    vm(row).note = 'Simscape Multibody not available in this run';
end

%% R8-R10: actuator sizing per tool case
if has(ev, 'torque_sizing')
    sz = ev.torque_sizing.sizing;
    names = {sz.name};
    case_rows = {'R8', params.analysis.nominal_torch_case; ...
        'R9', 'heavy_3p25kg'; 'R10', 'long_tool_2p25kg'};
    for r = 1:size(case_rows, 1)
        z = sz(strcmp(names, case_rows{r, 2}));
        if isempty(z)
            continue
        end
        margins = [z.margin_peak; z.margin_rms; z.margin_speed];
        [m_min, idx] = min(margins(:));
        [kind, joint] = ind2sub(size(margins), idx);
        kinds = {'peak', 'RMS', 'speed'};
        set_row(case_rows{r, 1}, sprintf('%.2f (%s, %s)', m_min, ...
            kinds{kind}, params.robot.joint_labels{joint}), z.all_passed);
    end
    row = find_row('R10');
    if strcmp(vm(row).status, 'FAIL')
        vm(row).accepted = true;
        vm(row).note = ['Known limitation (decision 2026-12-03): FHA-11C ' ...
            'kept at J4-J6; a real-length tool needs FHA-14C there ' ...
            '(CAD/ACTUATOR_SELECTION.md section 3).'];
    end
end

%% R11: collisions
if has(ev, 'collision_report')
    ch = ev.collision_report.checks;
    set_row('R11', sprintf('%.1f / %.1f / %.1f mm', 1e3*ch(1).value_m, ...
        1e3*ch(2).value_m, 1e3*ch(3).value_m), all([ch.passed]));
end

%% R12-R14: closed loop
if has(ev, 'control')
    cases = ev.control_cases;
    req = find([cases.requirement]);
    rms_ = arrayfun(@(k) ev.control(k).metrics.rms_tcp_error_m, req);
    peak_ = arrayfun(@(k) ev.control(k).metrics.peak_tcp_error_m, req);
    [~, w] = max(peak_);
    set_row('R12', sprintf('%.4f / %.4f mm (worst: %s)', 1e3*max(rms_), ...
        1e3*max(peak_), cases(req(w)).name), ...
        max(rms_) <= c.control_rms_tcp_error_m && ...
        max(peak_) <= c.control_peak_tcp_error_m);
    settle = [];
    for k = req
        m = ev.control(k).metrics;
        settle = [settle, m.settle_on_s, m.settle_off_s]; %#ok<AGROW>
    end
    settle = settle(~isnan(settle));
    if ~isempty(settle)
        set_row('R13', sprintf('%.3f s', max(settle)), ...
            max(settle) <= c.control_settle_time_s);
    end
    sat = 0;
    for k = req
        sat = max(sat, max(ev.control(k).metrics.saturated_fraction));
    end
    set_row('R14', sprintf('%.2f %%', 100*sat), sat == 0);
    stress = find(~[cases.requirement]);
    if ~isempty(stress)
        row = find_row('R14');
        m = ev.control(stress(1)).metrics;
        vm(row).note = sprintf(['Stress case %s (not a requirement): ' ...
            'clipped %.0f %% of steps, peak TCP error %.1f mm.'], ...
            cases(stress(1)).name, 100*max(m.saturated_fraction), ...
            1e3*m.peak_tcp_error_m);
    end
end

%% R15: design loop
if has(ev, 'design')
    ds = ev.design;
    in_f = ~isempty(ds.current_index) && ds.feasible(ds.current_index);
    txt = sprintf('%d of %d designs feasible; rev. C Phi = %.3f', ...
        ds.num_feasible, numel(ds.feasible), ds.phi(ds.current_index));
    if ~isempty(ds.best_index)
        txt = sprintf('%s, best Phi = %.3f at %.3f/%.3f m', txt, ...
            ds.phi(ds.best_index), ds.data(ds.best_index, 1), ...
            ds.data(ds.best_index, 2));
    end
    set_row('R15', txt, in_f);
end

%% R16: tests
if has(ev, 'tests')
    set_row('R16', sprintf('%d of %d suites', nnz(ev.tests.passed), ...
        numel(ev.tests.passed)), all(ev.tests.passed));
end

    function set_row(id, value, passed)
        k = find_row(id);
        vm(k).value = value;
        if passed
            vm(k).status = 'PASS';
        else
            vm(k).status = 'FAIL';
        end
    end

    function k = find_row(id)
        k = find(strcmp({vm.id}, id), 1);
    end
end

function tf = has(ev, name)
tf = isfield(ev, name) && ~isempty(ev.(name));
end
