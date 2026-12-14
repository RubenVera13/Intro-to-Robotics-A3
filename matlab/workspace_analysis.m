function ws = workspace_analysis(params, path_position_m, R_torch, opts)
%WORKSPACE_ANALYSIS Workspace W = f(Q) and task-region coverage evidence.
%   ws = WORKSPACE_ANALYSIS(params, path_position_m, R_torch) gives two
%   kinds of evidence that the design covers the task (course Lesson 10, script 3):
%
%   1. Sampled workspace. params.workspace.num_samples joint vectors are
%      drawn uniformly inside the joint limits and mapped through the
%      forward kinematics: ws.cloud_m (N-by-3 weld-tip positions). This is
%      W(x_d) = f_xd(Q) for position; it is plotted against the plate and
%      the weld paths.
%   2. Task-region grid. The plate top face (z = workpiece top) and the
%      clearance plane (z + params.trajectory.clearance_m) are gridded with
%      params.workspace.grid_step_m. Each point is solved with the welding
%      torch axis R_torch(:, 3) by dls_ik_pose.m (joint limits enforced).
%      ws.grid: x_m, y_m, z_m, ok, sigma_min, manipulability (Yoshikawa
%      w = sqrt(det(J J')) = product of the singular values of the 6x7 J),
%      limit_distance_rad (smallest distance to a joint limit).
%
%   Summary fields: ws.coverage (share of grid points reached),
%   ws.min_sigma_grid, ws.max_reach_ratio_path (from
%   check_path_reachability), ws.path_inside_cloud_box (path within the
%   bounding box of the sampled workspace).
%   opts.num_samples / opts.grid_step_m override params (tests).
%   Core MATLAB only.

if nargin < 4
    opts = struct();
end
num_samples = params.workspace.num_samples;
if isfield(opts, 'num_samples')
    num_samples = opts.num_samples;
end
step = params.workspace.grid_step_m;
if isfield(opts, 'grid_step_m')
    step = opts.grid_step_m;
end

%% 1. Monte Carlo workspace
lim = params.robot.joint_limits_rad;
old_rng = rng;
rng(params.workspace.random_seed, 'twister');
u = rand(num_samples, size(lim, 1));
rng(old_rng);
q_samples = lim(:, 1)' + u .* (lim(:, 2) - lim(:, 1))';
T = forward_kinematics_tip(q_samples, params);
ws.cloud_m = squeeze(T(1:3, 4, :))';
ws.cloud_q = q_samples;
lo = min(ws.cloud_m, [], 1);
hi = max(ws.cloud_m, [], 1);
ws.path_inside_cloud_box = all(all(path_position_m >= lo & ...
    path_position_m <= hi));

reach = check_path_reachability(path_position_m, R_torch, params);
ws.max_reach_ratio_path = reach.max_reach_ratio;
ws.max_reach_m = reach.max_reach_m;

%% 2. Task-region grid with the torch orientation
c = params.environment.workpiece_center_m;
sz = params.environment.workpiece_size_m;
xs = c(1) - sz(1)/2 : step : c(1) + sz(1)/2 + 1e-9;
ys = c(2) - sz(2)/2 : step : c(2) + sz(2)/2 + 1e-9;
zs = [c(3), c(3) + params.trajectory.clearance_m];
[X, Y] = meshgrid(xs, ys);              % rows: y, columns: x
num_pts = numel(X);
a_target = R_torch(:, 3);
ws.grid.x_m = xs;
ws.grid.y_m = ys;
ws.grid.z_m = zs;
ws.grid.ok = false(numel(ys), numel(xs), numel(zs));
ws.grid.sigma_min = nan(size(ws.grid.ok));
ws.grid.manipulability = nan(size(ws.grid.ok));
ws.grid.limit_distance_rad = nan(size(ws.grid.ok));
q_start = params.ik.initial_guess_rad;
for iz = 1:numel(zs)
    q_prev = q_start;
    for ix = 1:numel(xs)
        % Serpentine order so every solve starts from a neighbour.
        if mod(ix, 2) == 1
            iy_list = 1:numel(ys);
        else
            iy_list = numel(ys):-1:1;
        end
        for iy = iy_list
            p = [X(iy, ix), Y(iy, ix), zs(iz)];
            [q, ok] = dls_ik_pose(q_prev, p, a_target, params);
            if ~ok
                % Second try from the nominal start.
                [q, ok] = dls_ik_pose(q_start, p, a_target, params, ...
                    struct('max_iter', 400));
            end
            if ok
                q_prev = q;
                J = geometric_jacobian(q, params);
                sv = svd(J);
                ws.grid.ok(iy, ix, iz) = true;
                ws.grid.sigma_min(iy, ix, iz) = min(sv);
                ws.grid.manipulability(iy, ix, iz) = prod(sv);
                ws.grid.limit_distance_rad(iy, ix, iz) = min(min( ...
                    q - lim(:, 1)', lim(:, 2)' - q));
            end
        end
    end
end
ws.coverage = nnz(ws.grid.ok) / (num_pts * numel(zs));
ws.min_sigma_grid = min(ws.grid.sigma_min(:));
ws.num_grid_points = num_pts * numel(zs);
end
