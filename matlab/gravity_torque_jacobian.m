function tau_g = gravity_torque_jacobian(q, params, mp)
%GRAVITY_TORQUE_JACOBIAN Static gravity torques from tau = J' F (Craig 5.10).
%   tau_g = GRAVITY_TORQUE_JACOBIAN(q, params, mp) returns the 1x7 joint
%   torques [N*m] that hold the arm still at q [rad]. Each link weight
%   m_i g acts at its CoM; the actuators must balance it, so with the
%   linear CoM Jacobian Jv_ci (geometric_jacobian.m)
%       tau_g = - sum_i Jv_ci' (m_i g).
%   This is the static-force duality of Chapter 5 and must equal
%   rne_torques(q, 0, 0) and rigidBodyTree/gravityTorque.
%   Core MATLAB only.

if nargin < 3 || isempty(mp)
    mp = link_mass_properties(params);
end
g = params.environment.gravity_m_s2(:);
num_joints = size(params.robot.joint_axes, 1);
tau_g = zeros(1, num_joints);
for i = 1:num_joints
    J = geometric_jacobian(q, params, i, mp.com_m(i, :));
    tau_g = tau_g - (J(4:6, :)' * (mp.mass_kg(i) * g))';
end
end
