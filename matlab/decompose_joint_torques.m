function dec = decompose_joint_torques(motion, params, mp)
%DECOMPOSE_JOINT_TORQUES Split torques into M(q)qdd + V(q,qd) + G(q).
%   dec = DECOMPOSE_JOINT_TORQUES(motion, params, mp) evaluates, for every
%   sample of motion.q / qd / qdd (N-by-7), the terms of the configuration-
%   space equation (Craig 6.8)
%       tau = M(q) qdd + V(q, qd) + G(q)
%   with the Newton-Euler routine rne_torques.m (Walker-Orin method):
%       G(q)      = rne(q, 0, 0)            with gravity
%       V(q, qd)  = rne(q, qd, 0)           without gravity
%       M(q)(:,j) = rne(q, 0, e_j)          without gravity
%   It returns N-by-7 arrays dec.inertial_N_m (M qdd), dec.velocity_N_m
%   (V: Coriolis and centrifugal), dec.gravity_N_m (G) and dec.total_N_m
%   (their sum), plus per-sample checks of M:
%     dec.max_M_asymmetry   max |M - M'| over the path
%     dec.min_M_eig         smallest eigenvalue of M over the path (> 0)
%     dec.max_M_lagrange_diff  max |M_rne - M_lagrange| (mass_matrix_lagrange)
%     dec.peak_inertial_N_m, dec.peak_velocity_N_m, dec.peak_gravity_N_m
%                           1x7 peak |term| per joint
%   Core MATLAB only.

if nargin < 3 || isempty(mp)
    mp = link_mass_properties(params);
end
q = motion.q;
qd = motion.qd;
qdd = motion.qdd;
[num_samples, num_joints] = size(q);
zero_g = [0 0 0];
zero_row = zeros(1, num_joints);

dec.gravity_N_m = zeros(num_samples, num_joints);
dec.velocity_N_m = zeros(num_samples, num_joints);
dec.inertial_N_m = zeros(num_samples, num_joints);
dec.max_M_asymmetry = 0;
dec.min_M_eig = inf;
dec.max_M_lagrange_diff = 0;
E = eye(num_joints);
for k = 1:num_samples
    dec.gravity_N_m(k, :) = rne_torques(q(k, :), zero_row, zero_row, ...
        params, mp);
    dec.velocity_N_m(k, :) = rne_torques(q(k, :), qd(k, :), zero_row, ...
        params, mp, zero_g);
    M = rne_torques(repmat(q(k, :), num_joints, 1), ...
        zeros(num_joints), E, params, mp, zero_g)';   % column j = M e_j
    dec.inertial_N_m(k, :) = (M * qdd(k, :)')';
    dec.max_M_asymmetry = max(dec.max_M_asymmetry, max(abs(reshape(M - M', [], 1))));
    dec.min_M_eig = min(dec.min_M_eig, min(eig((M + M')/2)));
    M_lag = mass_matrix_lagrange(q(k, :), params, mp);
    dec.max_M_lagrange_diff = max(dec.max_M_lagrange_diff, ...
        max(abs(reshape(M - M_lag, [], 1))));
end
dec.total_N_m = dec.inertial_N_m + dec.velocity_N_m + dec.gravity_N_m;
dec.peak_inertial_N_m = max(abs(dec.inertial_N_m), [], 1);
dec.peak_velocity_N_m = max(abs(dec.velocity_N_m), [], 1);
dec.peak_gravity_N_m = max(abs(dec.gravity_N_m), [], 1);
end
