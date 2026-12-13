%% run_all.m — one command for the whole project
% From the repository root (a fresh clone is fine):
%     run('run_all.m')
% It
%   1. records the environment (MATLAB and toolbox versions, git commit,
%      mass-data status) in results/environment.txt;
%   2. runs the test suites in tests/ (core MATLAB, course model, dynamics);
%   3. runs matlab/run_simulation.m: path, IK, MATLAB and Simscape torques,
%      course-model checks, the Week 3 analysis (results/week3) and the
%      lesson 10 stage (workspace, closed-loop control, design study,
%      verification matrix in results/lesson10);
%   4. prints one pass/fail line per stage and saves the console output in
%      results/run_all_log.txt.
% A failing test suite does not stop the run; the summary at the end says
% which stage failed. Close all figures first if you want a clean set.

repo_root = fileparts(mfilename('fullpath'));
if isempty(repo_root)
    repo_root = pwd;
end
results_dir = fullfile(repo_root, 'results');
if ~exist(results_dir, 'dir')
    mkdir(results_dir);
end
log_file = fullfile(results_dir, 'run_all_log.txt');
if isfile(log_file)
    delete(log_file);
end
diary(log_file);
cleanup_diary = onCleanup(@() diary('off'));
addpath(fullfile(repo_root, 'matlab'));
run_all_start = tic;

%% 1. Environment
params_env = init_robot_params();
[git_status, git_commit] = system(sprintf('git -C "%s" rev-parse HEAD', ...
    repo_root));
if git_status ~= 0
    git_commit = 'unknown (git not found)';
end
[~, git_dirty] = system(sprintf('git -C "%s" status --porcelain', repo_root));
env_lines = {
    sprintf('Run started: %s', char(datetime('now', ...
        'Format', 'yyyy-MM-dd HH:mm:ss')))
    sprintf('Git commit: %s%s', strtrim(git_commit), ...
        repmat(' (uncommitted changes)', 1, double(~isempty(strtrim(git_dirty)))))
    sprintf('Computer: %s', computer)
    sprintf('MATLAB: %s', version)
    sprintf('Mass data: %s, CAD revision %s, report_ready = %d', ...
        params_env.dynamics.source, params_env.dynamics.cad.revision, ...
        params_env.dynamics.cad.report_ready)
    'Toolboxes:'};
v = ver;
for i = 1:numel(v)
    env_lines{end+1, 1} = sprintf('  %s %s %s', v(i).Name, v(i).Version, ...
        v(i).Release); %#ok<SAGROW>
end
env_lines{end+1, 1} = sprintf('SimMechanics license: %d', ...
    license('test', 'SimMechanics'));
fid = fopen(fullfile(results_dir, 'environment.txt'), 'w');
fprintf(fid, '%s\n', env_lines{:});
fclose(fid);
fprintf('%s\n', env_lines{:});

%% 2. Tests
suites = {'run_core_tests', 'run_model_tests', 'run_dynamics_tests', ...
    'run_analysis_tests', 'run_lesson10_tests'};
stage_names = {};
stage_passed = [];
for i = 1:numel(suites)
    fprintf('\n===== tests/%s.m =====\n', suites{i});
    try
        run(fullfile(repo_root, 'tests', [suites{i} '.m']));
        ok = true;
    catch err
        fprintf(2, 'FAILED: %s\n', err.message);
        ok = false;
    end
    stage_names{end+1} = ['tests/' suites{i}]; %#ok<SAGROW>
    stage_passed(end+1) = ok; %#ok<SAGROW>
end

%% 3. Pipeline
fprintf('\n===== matlab/run_simulation.m =====\n');
try
    run(fullfile(repo_root, 'matlab', 'run_simulation.m'));
    pipeline_ok = ik_report.passed && model_report.passed && ...
        collision_report.passed && week3_consistent && lesson10_ok && ...
        (isempty(dynamics_report) || dynamics_report.passed);
catch err
    fprintf(2, 'FAILED: %s\n', err.message);
    pipeline_ok = false;
end
stage_names{end+1} = 'run_simulation (IK, course, Week 3, Simscape, lesson 10)';
stage_passed(end+1) = pipeline_ok;

% R16 of the verification matrix: the test suites of this run.
if exist('verification', 'var') && exist('evidence', 'var')
    evidence.tests = struct('names', {stage_names(1:numel(suites))}, ...
        'passed', logical(stage_passed(1:numel(suites))));
    verification = verification_matrix(evidence, params);
    % Rewrite every lesson 10 file, so SUMMARY.txt shows R16 as well.
    write_lesson10_results(lesson10, verification, params, ...
        fullfile(results_dir, 'lesson10'), week3_analysis.status);
end

%% 4. Summary
fprintf('\n===== run_all summary (%.0f s) =====\n', toc(run_all_start));
for i = 1:numel(stage_names)
    if stage_passed(i)
        mark = 'PASS';
    else
        mark = 'FAIL';
    end
    fprintf('  %-55s %s\n', stage_names{i}, mark);
end
if exist('week3_analysis', 'var')
    fprintf('Torque results status: %s (see results/week3/SUMMARY.txt)\n', ...
        week3_analysis.status);
end
if exist('verification', 'var')
    fprintf('Verification matrix: %d PASS, %d FAIL (%d accepted limitation), %d NOT RUN (results/lesson10/verification_matrix.csv)\n', ...
        nnz(strcmp({verification.status}, 'PASS')), ...
        nnz(strcmp({verification.status}, 'FAIL')), ...
        nnz([verification.accepted]), ...
        nnz(strcmp({verification.status}, 'NOT RUN')));
end
if exist('dynamics_report', 'var') && isempty(dynamics_report)
    fprintf('Simscape stage skipped (Simscape Multibody not available).\n');
end
fprintf('Environment: results/environment.txt; log: results/run_all_log.txt\n');
clear cleanup_diary
