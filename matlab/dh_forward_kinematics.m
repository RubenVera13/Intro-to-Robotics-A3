function [T_tip, T_links] = dh_forward_kinematics(q, params)
%DH_FORWARD_KINEMATICS Torch-tip pose from the modified DH table (Craig).
%   [T_tip, T_links] = DH_FORWARD_KINEMATICS(q, params) returns a 4x4xN
%   array of base-to-weld_tip transforms for the N-by-7 joint matrix q
%   [rad], built only from params.robot.dh_table (see init_robot_params.m):
%
%       T_tip = T_01 * T_12 * ... * T_67 * Trans(z, dh_tool_d_m)
%       T_(i-1,i) = RotX(alpha_(i-1)) * TransX(a_(i-1))
%                   * RotZ(theta_i) * TransZ(d_i)
%
%   T_links (4x4x7, first sample only) holds the DH frames 0T1 ... 0T7.
%   The DH frames differ from the rigidBodyTree link frames by a constant
%   rotation, but the torch-tip frame is the same, so the result must match
%   forward_kinematics_tip.m (tests/run_core_tests.m checks this).
%   Core MATLAB only.

dh = params.robot.dh_table;
if isempty(dh)
    error('dh_forward_kinematics:noTable', ['params.robot.dh_table is ' ...
        'empty: the joint layout changed, so re-derive the DH table in ' ...
        'init_robot_params.m.']);
end
num_joints = size(dh, 1);
if size(q, 2) ~= num_joints
    error('dh_forward_kinematics:size', ...
        'Expected q to have %d columns, got %d.', num_joints, size(q, 2));
end

T_tool = eye(4);
T_tool(3, 4) = params.robot.dh_tool_d_m;
num_samples = size(q, 1);
T_tip = zeros(4, 4, num_samples);
T_links = zeros(4, 4, num_joints);
for n = 1:num_samples
    T = eye(4);
    for i = 1:num_joints
        T = T * dh_link_transform(dh(i, 1), dh(i, 2), dh(i, 3), ...
            q(n, i) + dh(i, 4));
        if n == 1
            T_links(:, :, i) = T;
        end
    end
    T_tip(:, :, n) = T * T_tool;
end
end

function T = dh_link_transform(a, alpha, d, theta)
% Craig eq. (3.6): link transform (i-1)T(i) in modified DH parameters.
ca = cos(alpha); sa = sin(alpha);
ct = cos(theta); st = sin(theta);
T = [ct,     -st,     0,    a
     st*ca,  ct*ca,  -sa,  -sa*d
     st*sa,  ct*sa,   ca,   ca*d
     0,      0,       0,    1];
end
