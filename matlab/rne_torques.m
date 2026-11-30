function tau = rne_torques(q, qd, qdd, params, mp, gravity_m_s2)
%RNE_TORQUES Joint torques by the iterative Newton-Euler algorithm (Craig 6.5).
%   tau = RNE_TORQUES(q, qd, qdd, params) returns the N-by-7 joint torques
%   [N*m] for N-by-7 joint positions [rad], velocities [rad/s] and
%   accelerations [rad/s^2]. It is an implementation of Craig's equations
%   (6.45)-(6.53), written out so the report can show the algorithm, and an
%   independent check of rigidBodyTree/inverseDynamics.
%
%   tau = RNE_TORQUES(..., mp) uses the mass properties mp from
%   link_mass_properties(params) (computed once if omitted).
%   tau = RNE_TORQUES(..., mp, gravity_m_s2) overrides the gravity vector
%   (default params.environment.gravity_m_s2); pass [0 0 0] to get the
%   gravity-free terms used by decompose_joint_torques.m.
%
%   Frames: link i's frame has its origin at joint i and turns about the
%   joint axis z_i (params.robot.joint_axes), as in build_welding_robot.m.
%   With iR(i-1) the rotation from the parent frame to link i and
%   P_i = joint_origins_xyz_m(i,:)' the joint origin in the parent frame:
%
%   Outward, i = 1..7 (base: w0 = wd0 = 0, vd0 = -g, so gravity acts as a
%   base acceleration):
%     w_i   = R' w_(i-1) + qd_i z_i
%     wd_i  = R' wd_(i-1) + (R' w_(i-1)) x (qd_i z_i) + qdd_i z_i
%     vd_i  = R' (wd_(i-1) x P_i + w_(i-1) x (w_(i-1) x P_i) + vd_(i-1))
%     vcd_i = wd_i x Pc_i + w_i x (w_i x Pc_i) + vd_i
%     F_i = m_i vcd_i,     N_i = Ic_i wd_i + w_i x (Ic_i w_i)
%   Inward, i = 7..1 (no external load on the torch):
%     f_i = R_(i+1) f_(i+1) + F_i
%     n_i = N_i + R_(i+1) n_(i+1) + Pc_i x F_i + P_(i+1) x (R_(i+1) f_(i+1))
%     tau_i = n_i . z_i
%   Ic_i is the inertia about the CoM in the link frame (mp.inertia_com,
%   [Ixx Iyy Izz Iyz Ixz Ixy], tensor elements). Core MATLAB only.

if nargin < 5 || isempty(mp)
    mp = link_mass_properties(params);
end
if nargin < 6 || isempty(gravity_m_s2)
    gravity_m_s2 = params.environment.gravity_m_s2;
end

origins = params.robot.joint_origins_xyz_m';      % 3x7, P_i
axes_ = params.robot.joint_axes';
num_joints = size(axes_, 2);
for i = 1:num_joints
    axes_(:, i) = axes_(:, i) / norm(axes_(:, i));
end
m = mp.mass_kg(:)';
Pc = mp.com_m';                                    % 3x7
Ic = zeros(3, 3, num_joints);
for i = 1:num_joints
    v = mp.inertia_com(i, :);
    Ic(:, :, i) = [v(1) v(6) v(5); v(6) v(2) v(4); v(5) v(4) v(3)];
end

num_samples = size(q, 1);
tau = zeros(num_samples, num_joints);
R = zeros(3, 3, num_joints + 1);                   % R(:,:,i) = (i-1)R(i)
R(:, :, num_joints + 1) = eye(3);
P_next = [origins(:, 2:end), zeros(3, 1)];         % P_(i+1); none past link 7

for n = 1:num_samples
    w_prev = zeros(3, 1);
    wd_prev = zeros(3, 1);
    vd_prev = -gravity_m_s2(:);
    F = zeros(3, num_joints);
    N = zeros(3, num_joints);

    % Outward iterations: velocities and accelerations.
    for i = 1:num_joints
        z = axes_(:, i);
        R(:, :, i) = axis_rotation(z, q(n, i));
        Rt = R(:, :, i)';
        P = origins(:, i);
        w_in = Rt * w_prev;
        w = w_in + qd(n, i) * z;
        wd = Rt * wd_prev + cross(w_in, qd(n, i) * z) + qdd(n, i) * z;
        vd = Rt * (cross(wd_prev, P) + cross(w_prev, cross(w_prev, P)) + ...
            vd_prev);
        vcd = cross(wd, Pc(:, i)) + cross(w, cross(w, Pc(:, i))) + vd;
        F(:, i) = m(i) * vcd;
        N(:, i) = Ic(:, :, i) * wd + cross(w, Ic(:, :, i) * w);
        w_prev = w;
        wd_prev = wd;
        vd_prev = vd;
    end

    % Inward iterations: forces, moments, and joint torques.
    f_next = zeros(3, 1);
    n_next = zeros(3, 1);
    for i = num_joints:-1:1
        Rn = R(:, :, i + 1);                       % iR(i+1)
        f_child = Rn * f_next;
        f = f_child + F(:, i);
        nn = N(:, i) + Rn * n_next + cross(Pc(:, i), F(:, i)) + ...
            cross(P_next(:, i), f_child);
        tau(n, i) = nn' * axes_(:, i);
        f_next = f;
        n_next = nn;
    end
end
end

function R = axis_rotation(u, angle)
% Rodrigues' formula for a rotation of angle [rad] about unit vector u.
K = [0 -u(3) u(2); u(3) 0 -u(1); -u(2) u(1) 0];
R = eye(3) + sin(angle)*K + (1 - cos(angle))*(K*K);
end
