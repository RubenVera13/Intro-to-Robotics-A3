function sizing = check_actuator_sizing(robot, motion, torques, params)
%CHECK_ACTUATOR_SIZING Compare joint requirements with the selected actuators.
%   sizing = CHECK_ACTUATOR_SIZING(robot, motion, torques, params) checks
%   the actuators in params.dynamics.actuator (CAD/ACTUATOR_SELECTION.md)
%   against three requirements per joint and prints a table:
%
%   * Peak torque on the path, for each speed factor in
%     params.dynamics.actuator.speed_factors (s = 2 traverses the same path
%     in half the time: qd -> s*qd, qdd -> s^2*qdd), against the maximum
%     (repeated peak) output torque.
%   * RMS torque on the nominal path, against the continuous torque.
%   * Worst static gravity torque over a grid of poses inside the joint
%     limits, against the maximum torque. The arm must be able to hold
%     itself in any pose, not only on the welding path.
%   * Peak joint speed (largest speed factor), against the maximum speed.
%
%   Actuator torque = link torque from inverseDynamics + rotor inertia
%   reflected to the output times qdd (the rigidBodyTree does not contain
%   the rotors). Friction and gear efficiency are not modelled.
%   Each requirement passes when datasheet value >= safety_factor * value.

a = params.dynamics.actuator;
sf = a.safety_factor;
labels = params.robot.joint_labels(:);
J_rotor = a.rotor_inertia_out_kg_m2(:)';

% Nominal path, rotor inertia included.
tau_act = torques.total_N_m + motion.qdd .* J_rotor;
rms_tau = sqrt(mean(tau_act.^2, 1));

% Path speed factors: tau(s) = M*s^2*qdd + s^2*C(q,qd) + g, so it is
% recomputed rather than scaled.
factors = a.speed_factors(:)';
peak_by_factor = zeros(numel(factors), numel(labels));
for f = 1:numel(factors)
    s = factors(f);
    if s == 1
        tau_s = tau_act;
    else
        tau_s = zeros(size(motion.q));
        for k = 1:size(motion.q, 1)
            tau_s(k, :) = inverseDynamics(robot, motion.q(k, :), ...
                s*motion.qd(k, :), s^2*motion.qdd(k, :));
        end
        tau_s = tau_s + s^2*motion.qdd .* J_rotor;
    end
    peak_by_factor(f, :) = max(abs(tau_s), [], 1);
end
peak_tau = max(peak_by_factor, [], 1);

% Static worst case over a pose grid (waist, tool roll and the twist
% beyond 90 deg do not change the gravity torques' magnitudes).
lim = params.robot.joint_limits_deg;
q2 = unique([lim(2,1):15:lim(2,2), 0, 90, lim(2,2)]);
q3 = unique([lim(3,1):20:lim(3,2), 0, lim(3,2)]);
q4 = [0 90];
q5 = unique([lim(5,1):30:lim(5,2), -90, 90]);
q6 = unique([lim(6,1), 0, lim(6,2)]);
static_tau = zeros(1, numel(labels));
for i2 = q2
    for i3 = q3
        for i4 = q4
            for i5 = q5
                for i6 = q6
                    q = deg2rad([0 i2 i3 i4 i5 i6 0]);
                    static_tau = max(static_tau, ...
                        abs(gravityTorque(robot, q)));
                end
            end
        end
    end
end

peak_speed_rpm = max(factors) * max(abs(motion.qd), [], 1) * 60/(2*pi);

max_t = a.max_torque_N_m(:)';
cont_t = a.cont_torque_N_m(:)';
max_n = a.max_speed_rpm(:)';
req_peak = sf * max(peak_tau, static_tau);
pass_peak = max_t >= req_peak;
pass_rms = cont_t >= sf * rms_tau;
pass_speed = max_n >= sf * peak_speed_rpm;

sizing.joints = table(labels, a.model(:), peak_tau', static_tau', ...
    rms_tau', max_t', cont_t', (max_t ./ max(peak_tau, static_tau))', ...
    (cont_t ./ rms_tau)', peak_speed_rpm', max_n', ...
    (pass_peak & pass_rms & pass_speed)', 'VariableNames', {'Joint', ...
    'Actuator', 'PathPeak_N_m', 'StaticWorst_N_m', 'PathRMS_N_m', ...
    'MaxTorque_N_m', 'ContTorque_N_m', 'MarginPeak', 'MarginRMS', ...
    'PeakSpeed_rpm', 'MaxSpeed_rpm', 'Passed'});
sizing.peak_by_speed_factor_N_m = array2table(peak_by_factor, ...
    'VariableNames', labels', 'RowNames', ...
    cellstr(compose('x%.2g', factors)));
sizing.actuator_torque_N_m = tau_act;
sizing.safety_factor = sf;
sizing.passed = all(pass_peak & pass_rms & pass_speed);

fprintf('\n=== Actuator sizing (safety factor %.2g) ===\n', sf);
fprintf(['Path peak = max over speed factors %s, incl. rotor inertia; ' ...
    'RMS = nominal path.\n'], mat2str(factors));
disp(sizing.joints);
disp(sizing.peak_by_speed_factor_N_m);
if sizing.passed
    fprintf('All selected actuators meet the requirements.\n');
else
    fprintf('Some actuators do NOT meet the requirements; see table.\n');
end
end
