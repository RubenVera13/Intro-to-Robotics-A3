function [q, ok, info] = dls_ik_pose(q0, p_target, a_target, params, opts)
%DLS_IK_POSE Damped least-squares IK for a TCP position and torch axis.
%   [q, ok, info] = DLS_IK_POSE(q0, p_target, a_target, params) moves the
%   weld tip to p_target (3-vector, base frame [m]) with the tool Z axis
%   along a_target (unit 3-vector), starting from q0 (1-by-7 [rad]).
%   Rotation about the torch axis is left free: the weld does not depend
%   on it and joint 7 (tool roll, +/-180 deg) can set it afterwards, so
%   reaching the 5-D target is equivalent to reaching the full pose.
%
%   Iteration (Craig Ch. 5 / Wampler damped least squares):
%     e   = [p_target - p(q);  a(q) x a_target]
%     dq  = J' (J J' + lambda^2 I)^-1 e  +  (I - J^+ J) k0 (q_mid - q)
%   with J = [Jv; Jw] from geometric_jacobian.m. The null-space term uses
%   the redundant seventh DOF to stay near the middle of the joint range.
%   q is clamped to the joint limits minus params.checks.joint_limit_margin_rad,
%   so a converged answer always respects the limits.
%
%   opts (optional struct): max_iter (200), tol_pos_m (1e-5),
%   tol_axis_rad (1e-4), lambda (0.02), k0 (0.05).
%   info: pos_error_m, axis_error_rad, iterations. Core MATLAB only.

if nargin < 5
    opts = struct();
end
max_iter = get_opt(opts, 'max_iter', 200);
tol_p = get_opt(opts, 'tol_pos_m', 1e-5);
tol_a = get_opt(opts, 'tol_axis_rad', 1e-4);
lambda = get_opt(opts, 'lambda', 0.02);
k0 = get_opt(opts, 'k0', 0.05);

limits = params.robot.joint_limits_rad;
margin = params.checks.joint_limit_margin_rad;
lo = limits(:, 1) + margin;
hi = limits(:, 2) - margin;
q_mid = (lo + hi) / 2;
q = min(max(q0(:), lo), hi);
p_target = p_target(:);
a_target = a_target(:) / norm(a_target);
n = numel(q);

ok = false;
for it = 1:max_iter
    kin = link_kinematics(q', params);
    p = kin.T_tip(1:3, 4);
    a = kin.T_tip(1:3, 3);
    e_p = p_target - p;
    e_a = cross(a, a_target);
    axis_err = atan2(norm(e_a), a' * a_target);
    if norm(e_p) < tol_p && axis_err < tol_a
        ok = true;
        break
    end
    if a' * a_target < 0          % more than 90 deg off: turn about any normal
        e_a = e_a + 0.5 * null_axis(a);
    end
    Jg = geometric_jacobian(q', params);
    J = [Jg(4:6, :); Jg(1:3, :)];
    e = [e_p; e_a];
    A = J * J' + lambda^2 * eye(6);
    dq = J' * (A \ e);
    J_pinv = J' / (J * J' + 1e-9 * eye(6));
    dq = dq + (eye(n) - J_pinv * J) * (k0 * (q_mid - q));
    step = norm(dq);
    if step > 0.3                 % keep each step in the linear region
        dq = dq * 0.3 / step;
    end
    q = min(max(q + dq, lo), hi);
end
q = q';
info.pos_error_m = norm(e_p);
info.axis_error_rad = axis_err;
info.iterations = it;
end

function v = get_opt(opts, name, default)
if isfield(opts, name) && ~isempty(opts.(name))
    v = opts.(name);
else
    v = default;
end
end

function v = null_axis(a)
[~, i] = min(abs(a));
e = zeros(3, 1);
e(i) = 1;
v = cross(a, e);
v = v / norm(v);
end
