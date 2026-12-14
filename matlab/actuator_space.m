function act = actuator_space(motion, params)
%ACTUATOR_SPACE Map joint-space motion to actuator space (Craig Sec. 3.6).
%   act = ACTUATOR_SPACE(motion, params) uses the harmonic-drive gear ratio
%   N_i of each joint (params.dynamics.actuator.gear_ratio) to map
%       theta_m,i = N_i q_i,   omega_m,i = N_i qd_i,
%   and the ideal (lossless) torque on the motor side tau_m,i = tau_i / N_i
%   is left to the caller, since it needs the joint torques.
%   motion holds q and qd (N-by-7, rad and rad/s). Output fields:
%     theta_m_rad, omega_m_rad_s  N-by-7 motor-side angle and speed
%     peak_motor_rpm, peak_joint_rpm  1-by-7 peak absolute speeds
%     gear_ratio                      1-by-7
%   Core MATLAB only.

N = params.dynamics.actuator.gear_ratio(:)';
if numel(N) ~= size(motion.q, 2)
    error('actuator_space:size', 'Need one gear ratio per joint.');
end
act.gear_ratio = N;
act.theta_m_rad = motion.q .* N;
act.omega_m_rad_s = motion.qd .* N;
to_rpm = 60 / (2*pi);
act.peak_joint_rpm = max(abs(motion.qd), [], 1) * to_rpm;
act.peak_motor_rpm = max(abs(act.omega_m_rad_s), [], 1) * to_rpm;
end
