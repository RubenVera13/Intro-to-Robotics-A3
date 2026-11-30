function jac = analyze_jacobian(motion, params)
%ANALYZE_JACOBIAN Singularity and manipulability measures along the path.
%   jac = ANALYZE_JACOBIAN(motion, params) evaluates the 6x7 geometric
%   Jacobian of the weld tip (geometric_jacobian.m) at every sample of
%   motion.q (N-by-7) and returns N-by-1 columns:
%     jac.rank              numerical rank of J (6 = full; 7R arm, so one
%                           redundant degree of freedom remains)
%     jac.sigma_min         smallest singular value of J
%     jac.manipulability    Yoshikawa measure w = sqrt(det(J*J')) =
%                           product of the singular values (mixed units)
%     jac.manip_position    w of the 3x7 linear-velocity part only [m^3]
%     jac.cond_position     condition number of the 3x7 linear part
%     jac.elbow_sin         |sin(q3)|; 0 = arm fully stretched (workspace-
%                           boundary singularity, Craig 5.8)
%     jac.wrist_align_deg   angle between the J4 and J7 axes; 0 = wrist
%                           aligned (interior singularity of the 6R sub-arm)
%   If motion.qd is present it also checks the velocity mapping
%   v_tip = J_v * qd against a finite difference of the tip position:
%     jac.tip_speed_m_s     N-by-1 |v_tip|
%     jac.velocity_check_m_s  max |J_v*qd - d(p_tip)/dt| (interior samples)
%   Summary values: jac.min_* and the sample index of each minimum.
%   Core MATLAB only.

q = motion.q;
num_samples = size(q, 1);
tol_rank = 1e-8;

jac.rank = zeros(num_samples, 1);
jac.sigma_min = zeros(num_samples, 1);
jac.manipulability = zeros(num_samples, 1);
jac.manip_position = zeros(num_samples, 1);
jac.cond_position = zeros(num_samples, 1);
jac.elbow_sin = abs(sin(q(:, 3)));
jac.wrist_align_deg = zeros(num_samples, 1);
has_qd = isfield(motion, 'qd') && ~isempty(motion.qd);
v_tip = zeros(num_samples, 3);
p_tip = zeros(num_samples, 3);

for k = 1:num_samples
    J = geometric_jacobian(q(k, :), params);
    s = svd(J);
    jac.rank(k) = nnz(s > tol_rank);
    jac.sigma_min(k) = s(end);
    jac.manipulability(k) = prod(s);
    s_v = svd(J(4:6, :));
    jac.manip_position(k) = prod(s_v);
    jac.cond_position(k) = s_v(1) / max(s_v(end), eps);

    kin = link_kinematics(q(k, :), params);
    c = abs(dot(kin.z_joint(:, 4), kin.z_joint(:, 7)));
    jac.wrist_align_deg(k) = acosd(min(1, c));
    p_tip(k, :) = kin.T_tip(1:3, 4)';
    if has_qd
        v_tip(k, :) = (J(4:6, :) * motion.qd(k, :)')';
    end
end

[jac.min_sigma, jac.idx_min_sigma] = min(jac.sigma_min);
[jac.min_manipulability, jac.idx_min_manipulability] = ...
    min(jac.manipulability);
[jac.min_manip_position, jac.idx_min_manip_position] = ...
    min(jac.manip_position);
jac.max_cond_position = max(jac.cond_position);
jac.min_elbow_sin = min(jac.elbow_sin);
jac.min_wrist_align_deg = min(jac.wrist_align_deg);
jac.full_rank = all(jac.rank == 6);

if has_qd && num_samples >= 3
    dt = params.trajectory.sample_time_s;
    v_fd = (p_tip(3:end, :) - p_tip(1:end-2, :)) / (2*dt);
    jac.tip_speed_m_s = vecnorm(v_tip, 2, 2);
    jac.velocity_check_m_s = max(vecnorm(v_tip(2:end-1, :) - v_fd, 2, 2));
else
    jac.tip_speed_m_s = [];
    jac.velocity_check_m_s = NaN;
end
end
