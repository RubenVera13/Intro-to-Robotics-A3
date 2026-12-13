function [M, h, Jv_tip, p_tip] = arm_dynamics_terms(model, q, qd, qdd)
%ARM_DYNAMICS_TERMS Fast M(q), h(q, qd) and tip Jacobian for simulation.
%   model = ARM_DYNAMICS_TERMS(params, mp) precomputes the constant data
%   (joint origins and axes, link masses, CoMs and inertias from
%   link_mass_properties) once.
%
%   [M, h, Jv_tip, p_tip] = ARM_DYNAMICS_TERMS(model, q, qd) returns, for
%   one 1-by-7 state,
%     M       7x7 joint-space mass matrix (rigid bodies only)
%     h       7x1 velocity + gravity torque, so  tau = M qdd + h
%     Jv_tip  3x7 linear-velocity Jacobian of the weld tip (base frame)
%     p_tip   3x1 weld-tip position (base frame)
%   tau = ARM_DYNAMICS_TERMS(model, q, qd, qdd) returns the full
%   inverse-dynamics torque instead (used by the tests to compare with
%   rne_torques.m).
%
%   Same equations as rne_torques.m (Newton-Euler, Craig 6.5) and
%   mass_matrix_lagrange.m (M = sum m Jv_c' Jv_c + Jw' I Jw), written in
%   the base frame with one kinematics pass so that closed_loop_sim.m can
%   call it every millisecond. Core MATLAB only.

if nargin <= 2
    if nargin < 2
        q = [];
    end
    M = build_model(model, q);   % called as (params, mp)
    return
end

n = model.n;
q = q(:);
qd = qd(:);
if nargin < 4
    qdd = zeros(n, 1);
    want_tau = false;
else
    qdd = qdd(:);
    want_tau = true;
end

%% Kinematics: joint axes z, joint points p, CoMs pc, world inertias
z = zeros(3, n);
p = zeros(3, n);
pc = zeros(3, n);
Iw = zeros(3, 3, n);
R = eye(3);
o = zeros(3, 1);
for k = 1:n
    o = o + R * model.origins(:, k);
    u = model.axes(:, k);
    z(:, k) = R * u;
    p(:, k) = o;
    c = cos(q(k));
    s = sin(q(k));
    K = [0 -u(3) u(2); u(3) 0 -u(1); -u(2) u(1) 0];
    R = R * (eye(3) + s * K + (1 - c) * (K * K));
    pc(:, k) = o + R * model.com(:, k);
    Iw(:, :, k) = R * model.Ic(:, :, k) * R';
end
p_tip = o + R * model.tip;

%% Newton-Euler in the base frame (gravity as a base acceleration)
w = zeros(3, 1);
wd = zeros(3, 1);
a = -model.gravity;            % acceleration of the current joint point
p_prev = zeros(3, 1);
F = zeros(3, n);
N = zeros(3, n);
for k = 1:n
    r = p(:, k) - p_prev;      % joint k point is fixed to link k-1
    a = a + cr(wd, r) + cr(w, cr(w, r));
    w_new = w + z(:, k) * qd(k);
    wd = wd + cr(w, z(:, k) * qd(k)) + z(:, k) * qdd(k);
    w = w_new;
    rc = pc(:, k) - p(:, k);
    ac = a + cr(wd, rc) + cr(w, cr(w, rc));
    F(:, k) = model.m(k) * ac;
    N(:, k) = Iw(:, :, k) * wd + cr(w, Iw(:, :, k) * w);
    p_prev = p(:, k);
end
tau = zeros(n, 1);
f = zeros(3, 1);
nn = zeros(3, 1);
for k = n:-1:1
    if k < n
        nn = nn + cr(p(:, k + 1) - p(:, k), f);
    end
    nn = N(:, k) + cr(pc(:, k) - p(:, k), F(:, k)) + nn;
    f = F(:, k) + f;
    tau(k) = z(:, k)' * nn;
end
if want_tau
    M = tau;
    return
end
h = tau;

%% Mass matrix from the CoM Jacobians
M = zeros(n);
for i = 1:n
    Jv = zeros(3, n);
    Jw = zeros(3, n);
    for j = 1:i
        Jw(:, j) = z(:, j);
        Jv(:, j) = cr(z(:, j), pc(:, i) - p(:, j));
    end
    M = M + model.m(i) * (Jv' * Jv) + Jw' * Iw(:, :, i) * Jw;
end
M = (M + M') / 2;

if nargout > 2
    Jv_tip = zeros(3, n);
    for j = 1:n
        Jv_tip(:, j) = cr(z(:, j), p_tip - p(:, j));
    end
end
end

function model = build_model(params, mp)
if nargin < 2 || isempty(mp)
    mp = link_mass_properties(params);
end
model.origins = params.robot.joint_origins_xyz_m';
axes_ = params.robot.joint_axes';
model.n = size(axes_, 2);
for k = 1:model.n
    axes_(:, k) = axes_(:, k) / norm(axes_(:, k));
end
model.axes = axes_;
model.tip = params.robot.weld_tip_offset_xyz_m(:);
model.m = mp.mass_kg(:);
model.com = mp.com_m';
model.Ic = zeros(3, 3, model.n);
for k = 1:model.n
    v = mp.inertia_com(k, :);
    model.Ic(:, :, k) = [v(1) v(6) v(5); v(6) v(2) v(4); v(5) v(4) v(3)];
end
model.gravity = params.environment.gravity_m_s2(:);
end

function c = cr(a, b)
% Cross product of two 3x1 vectors (inline: much faster than cross.m).
c = [a(2)*b(3) - a(3)*b(2); a(3)*b(1) - a(1)*b(3); a(1)*b(2) - a(2)*b(1)];
end
