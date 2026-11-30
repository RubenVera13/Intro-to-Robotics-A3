function J = geometric_jacobian(q, params, link_index, point_local_m)
%GEOMETRIC_JACOBIAN Geometric Jacobian of a point on the arm (Craig Ch. 5).
%   J = GEOMETRIC_JACOBIAN(q, params) returns the 6x7 Jacobian of the
%   weld_tip frame for one joint vector q [rad], in the base frame, with
%   rows [angular velocity; linear velocity]:
%
%       [omega; v] = J * qd
%
%   This is the same row order as rigidBodyTree/geometricJacobian, which
%   tests/run_dynamics_tests.m compares it against.
%
%   J = GEOMETRIC_JACOBIAN(q, params, link_index, point_local_m) gives the
%   Jacobian of a point fixed to link link_index (1..7), given in that
%   link's frame [m], e.g. its center of mass. Columns of joints beyond
%   link_index are zero.
%
%   For revolute joint j with unit axis z_j through point p_j (base frame):
%       J(:, j) = [z_j; z_j x (p - p_j)]
%   Core MATLAB only.

kin = link_kinematics(q, params);
num_joints = size(kin.z_joint, 2);
if nargin < 3
    p = kin.T_tip(1:3, 4);
    link_index = num_joints;
else
    p_h = kin.T_link(:, :, link_index) * [point_local_m(:); 1];
    p = p_h(1:3);
end

J = zeros(6, num_joints);
for j = 1:link_index
    z = kin.z_joint(:, j);
    J(1:3, j) = z;
    J(4:6, j) = cross(z, p - kin.p_joint(:, j));
end
end
