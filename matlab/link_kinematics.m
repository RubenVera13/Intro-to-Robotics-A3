function kin = link_kinematics(q, params)
%LINK_KINEMATICS World poses of every link frame and joint axis.
%   kin = LINK_KINEMATICS(q, params) for one 1-by-7 joint vector q [rad]
%   returns
%     kin.T_link   4x4x7, base -> link k frame (the rigidBodyTree body frame)
%     kin.z_joint  3x7, unit joint axis k in the base frame
%     kin.p_joint  3x7, origin of joint k in the base frame
%     kin.T_tip    4x4, base -> weld_tip frame
%   It follows the same chain as forward_kinematics_tip.m (fixed
%   translation to the joint frame, then a rotation about the joint axis)
%   and is the building block of geometric_jacobian.m and
%   mass_matrix_lagrange.m. Core MATLAB only.

origins = params.robot.joint_origins_xyz_m;
axes_ = params.robot.joint_axes;
num_joints = size(axes_, 1);
q = q(:)';
if numel(q) ~= num_joints
    error('link_kinematics:size', 'Expected %d joint angles, got %d.', ...
        num_joints, numel(q));
end

kin.T_link = zeros(4, 4, num_joints);
kin.z_joint = zeros(3, num_joints);
kin.p_joint = zeros(3, num_joints);
T = eye(4);
for k = 1:num_joints
    T = T * [eye(3), origins(k, :)'; 0 0 0 1];
    u = axes_(k, :)' / norm(axes_(k, :));
    kin.z_joint(:, k) = T(1:3, 1:3) * u;
    kin.p_joint(:, k) = T(1:3, 4);
    T = T * [axis_rotation(u, q(k)), zeros(3, 1); 0 0 0 1];
    kin.T_link(:, :, k) = T;
end
kin.T_tip = T * [eye(3), params.robot.weld_tip_offset_xyz_m(:); 0 0 0 1];
end

function R = axis_rotation(u, angle)
% Rodrigues' formula (Craig eq. 2.80) for a rotation about unit vector u.
K = [0 -u(3) u(2); u(3) 0 -u(1); -u(2) u(1) 0];
R = eye(3) + sin(angle)*K + (1 - cos(angle))*(K*K);
end
