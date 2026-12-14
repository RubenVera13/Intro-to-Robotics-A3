function ik4 = analyze_inverse_kinematics(q_path, position_m, R_goal, params)
%ANALYZE_INVERSE_KINEMATICS Course Ch. 4 checks of the path IK solution.
%   ik4 = ANALYZE_INVERSE_KINEMATICS(q_path, position_m, R_goal, params)
%   compares the numerical IK of generate_welding_ik (N-by-7 joint path
%   q_path [rad]) with the closed-form solution of closed_form_ik.m, for
%   the commanded tip positions position_m (N-by-3 [m]) and torch
%   orientation R_goal (3x3, or 3x3xN). Core MATLAB only.
%
%   Fields of ik4 (Craig Ch. 4 topic in brackets):
%     max_cos_q3          max |c3| on the path [existence: < 1 inside
%                         the reachable shell]
%     max_dq_achieved     max |q_closed - q_path| [rad] when the closed
%                         form is fed the pose the path actually reaches
%                         (FK of q_path) and q4 from the path: identity
%     max_dq_goal         same, fed the commanded goal poses: the error
%                         of the numerical solver plus smoothing
%     max_pose_error      max element difference between FK of every
%                         closed-form row (8 branches, and the q4 sweep
%                         samples) and the target [multiple solutions]
%     branch              1-by-3 [waist elbow wrist] signs of the branch
%                         the path uses, branch_constant true when it never
%                         changes [solution selection]
%     num_in_limits       N-by-1 number of the 8 branches inside the joint
%                         limits (with params.checks.joint_limit_margin_rad)
%     max_null_arm        max over sampled poses of |n(1:3)|, n the unit
%                         null vector of the 6x7 Jacobian: 0 means the
%                         self-motion lives in the wrist only [redundancy]
%     q4_interval_rad     M-by-2 [lower upper] q4 range, around the path
%                         value, over which the path branch keeps all
%                         joints inside the limits; sample_idx its rows
%     min_q4_range_rad    narrowest such interval along the path

limits = params.robot.joint_limits_rad;
margin = params.checks.joint_limit_margin_rad;
lo = limits(:, 1)' + margin;
hi = limits(:, 2)' - margin;
cfg = params.ik.closed_form;
num_samples = size(q_path, 1);
if ndims(R_goal) == 2
    R_goal = repmat(R_goal, 1, 1, num_samples);
end

T_path = forward_kinematics_tip(q_path, params);
ik4.cos_q3 = zeros(num_samples, 1);
ik4.num_in_limits = zeros(num_samples, 1);
ik4.dq_achieved = zeros(num_samples, 1);
ik4.dq_goal = zeros(num_samples, 1);
branch_idx = zeros(num_samples, 1);
max_pose_error = 0;
for k = 1:num_samples
    [Q, branch, info] = closed_form_ik(T_path(:, :, k), q_path(k, 4), ...
        params);
    ik4.cos_q3(k) = info.cos_q3;
    max_pose_error = max(max_pose_error, ...
        pose_error(Q, T_path(:, :, k), params));
    in_lim = all(Q >= lo & Q <= hi, 2);
    ik4.num_in_limits(k) = nnz(in_lim);
    dq = max(abs(wrap_to_pi(Q - q_path(k, :))), [], 2);
    [ik4.dq_achieved(k), branch_idx(k)] = min(dq);

    T_goal = [R_goal(:, :, k), position_m(k, :)'; 0 0 0 1];
    Q_goal = closed_form_ik(T_goal, q_path(k, 4), params);
    ik4.dq_goal(k) = max(abs(wrap_to_pi( ...
        Q_goal(branch_idx(k), :) - q_path(k, :))));
end
ik4.max_cos_q3 = max(abs(ik4.cos_q3));
ik4.max_dq_achieved = max(ik4.dq_achieved);
ik4.max_dq_goal = max(ik4.dq_goal);
ik4.branch_idx = branch_idx;
ik4.branch_constant = all(branch_idx == branch_idx(1));
[~, branch_rows] = closed_form_ik(T_path(:, :, 1), q_path(1, 4), params);
ik4.branch = branch_rows(branch_idx(1), :);
ik4.branch_text = branch_text(ik4.branch);

%% Redundancy: null space of J and the q4 self-motion interval
sub = unique([1:cfg.every_n_samples:num_samples, num_samples]);
q4_grid = (limits(4, 1):deg2rad(cfg.q4_step_deg):limits(4, 2))';
ik4.sample_idx = sub(:);
ik4.q4_interval_rad = zeros(numel(sub), 2);
ik4.max_null_arm = 0;
for m = 1:numel(sub)
    k = sub(m);
    [~, ~, V] = svd(geometric_jacobian(q_path(k, :), params));
    ik4.max_null_arm = max(ik4.max_null_arm, max(abs(V(1:3, end))));

    ok = false(numel(q4_grid), 1);
    for g = 1:numel(q4_grid)
        Q = closed_form_ik(T_path(:, :, k), q4_grid(g), params);
        q_g = Q(branch_idx(k), :);
        ok(g) = all(q_g >= lo & q_g <= hi);
        if mod(g - 1, cfg.pose_check_every_n_q4) == 0
            max_pose_error = max(max_pose_error, ...
                pose_error(q_g, T_path(:, :, k), params));
        end
    end
    [~, g0] = min(abs(q4_grid - q_path(k, 4)));
    a = g0;
    b = g0;
    if ok(g0)
        while a > 1 && ok(a - 1)
            a = a - 1;
        end
        while b < numel(q4_grid) && ok(b + 1)
            b = b + 1;
        end
        ik4.q4_interval_rad(m, :) = [q4_grid(a), q4_grid(b)];
    else
        ik4.q4_interval_rad(m, :) = q_path(k, 4);   % no range: width 0
    end
end
ik4.max_pose_error = max_pose_error;
ik4.min_q4_range_rad = min(diff(ik4.q4_interval_rad, 1, 2));
end

function err = pose_error(Q, T_target, params)
T = forward_kinematics_tip(Q, params);
err = max(max(max(abs(T - T_target))));
end

function a = wrap_to_pi(a)
a = mod(a + pi, 2*pi) - pi;
end

function txt = branch_text(b)
waist = {'back', 'front'};
txt = sprintf('waist %s, elbow %s, wrist %s', waist{(b(1) > 0) + 1}, ...
    sign_char(b(2)), sign_char(b(3)));
end

function c = sign_char(s)
if s > 0
    c = '+';
else
    c = '-';
end
end
