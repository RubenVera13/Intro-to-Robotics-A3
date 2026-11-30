function M = mass_matrix_lagrange(q, params, mp)
%MASS_MATRIX_LAGRANGE Joint-space mass matrix from the kinetic energy.
%   M = MASS_MATRIX_LAGRANGE(q, params, mp) returns the 7x7 mass matrix for
%   one joint vector q [rad], using the Lagrangian route (Craig 6.9): the
%   kinetic energy of link i is
%       k_i = 1/2 m_i vc_i' vc_i + 1/2 w_i' (R_i Ic_i R_i') w_i,
%   with vc_i = Jv_ci qd and w_i = Jw_i qd (geometric_jacobian.m at the
%   CoM, base frame), so  K = 1/2 qd' M qd  with
%       M(q) = sum_i ( m_i Jv_ci' Jv_ci + Jw_i' R_i Ic_i R_i' Jw_i ).
%   It shares no code with rne_torques.m, so agreement between the two is
%   an independent check of both. Core MATLAB only.

if nargin < 3 || isempty(mp)
    mp = link_mass_properties(params);
end
kin = link_kinematics(q, params);
num_joints = size(kin.z_joint, 2);
M = zeros(num_joints);
for i = 1:num_joints
    J = geometric_jacobian(q, params, i, mp.com_m(i, :));
    Jw = J(1:3, :);
    Jv = J(4:6, :);
    v = mp.inertia_com(i, :);
    Ic = [v(1) v(6) v(5); v(6) v(2) v(4); v(5) v(4) v(3)];
    Ri = kin.T_link(1:3, 1:3, i);
    M = M + mp.mass_kg(i) * (Jv' * Jv) + Jw' * (Ri * Ic * Ri') * Jw;
end
M = (M + M') / 2;
end
