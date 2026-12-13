function cl = closed_loop_sim(motion, time_s, params, case_def, opts)
%CLOSED_LOOP_SIM Closed-loop forward-dynamics simulation of the weld path.
%   cl = CLOSED_LOOP_SIM(motion, time_s, params, case_def) simulates the
%   arm under computed-torque control along the reference motion (motion.q,
%   .qd, .qdd, N-by-7, sampled at time_s) for one entry of
%   params.control.cases. Unlike the Simscape model, which is driven by the
%   motion and returns the torque (inverse dynamics), here the torque is
%   the controller output and the motion is the result (forward dynamics):
%
%   Controller (runs every params.control.dt_s, uses the NOMINAL model):
%     e   = q_ref - q_meas,   ed = qd_ref - qd_est,   ei = integral of e
%     tau = (M^(q_meas) + Jr) (qdd_ref + Kd ed + Kp e + Ki ei) + h^(q_meas, qd_est)
%     tau = min(max(tau, -tau_lim), tau_lim)      (actuator saturation)
%   Plant (the simulated robot, possibly with a different tool package):
%     (M(q) + Jr) qdd = tau + Jv_tip(q)' F_ext - h(q, qd)
%   integrated with the semi-implicit Euler method at the same step.
%   Jr = diag(rotor_inertia_out_kg_m2) is the reflected rotor inertia, so
%   tau is the actuator (output-side) torque, as in check_actuator_sizing.
%   q_meas = q + noise; qd_est is a first-order filtered backward
%   difference of q_meas. The integral is frozen on a saturated joint
%   (anti-windup).
%
%   cl = CLOSED_LOOP_SIM(..., opts) with opts.t_end_s simulates only the
%   first t_end_s seconds of the (scaled) path (used by the tests).
%
%   Output (stored every params.control.store_every steps):
%     cl.time_s, cl.q, cl.q_ref, cl.tau_N_m, cl.tcp_error_m (N-by-1)
%     cl.metrics: rms_tcp_error_m, peak_tcp_error_m, peak_joint_error_rad,
%       peak_tau_N_m, rms_tau_N_m (1-by-7), tau_limit_N_m (1-by-7),
%       saturated_fraction (1-by-7, share of steps clipped), peak_power_W
%       (max over time of sum |tau_j qd_j|), energy_J (integral of the
%       positive mechanical power), settle_on_s / settle_off_s (time until
%       the TCP error stays within settle_band_m after the force starts /
%       ends; NaN without a force), peak_tcp_error_force_m
%   Core MATLAB only.

if nargin < 5
    opts = struct();
end
ctl = params.control;
act = params.dynamics.actuator;
n = size(motion.q, 2);
s = case_def.speed_factor;

%% Reference on the controller time grid
t_ref = time_s(:) / s;
dt = ctl.dt_s;
t_end = t_ref(end);
if isfield(opts, 't_end_s') && ~isempty(opts.t_end_s)
    t_end = min(t_end, opts.t_end_s);
end
t = (0:dt:t_end)';
num_steps = numel(t);
q_r = interp1(t_ref, motion.q, t, 'linear');
qd_r = interp1(t_ref, s * motion.qd, t, 'linear');
qdd_r = interp1(t_ref, s^2 * motion.qdd, t, 'linear');

%% Models: controller (nominal tool) and plant (case tool)
torch_names = {params.analysis.torch_cases.name};
p_nom = set_tool_payload(params, params.analysis.torch_cases( ...
    strcmp(torch_names, params.analysis.nominal_torch_case)));
idx_plant = find(strcmp(torch_names, case_def.plant_torch_case), 1);
if isempty(idx_plant)
    error('closed_loop_sim:torch', 'Unknown tool case "%s".', ...
        case_def.plant_torch_case);
end
p_plant = set_tool_payload(params, params.analysis.torch_cases(idx_plant));
model_ctl = arm_dynamics_terms(p_nom, link_mass_properties(p_nom));
model_plant = arm_dynamics_terms(p_plant, link_mass_properties(p_plant));
same_model = idx_plant == find(strcmp(torch_names, ...
    params.analysis.nominal_torch_case), 1);
Jr = diag(act.rotor_inertia_out_kg_m2(:));

%% Gains and limits
wn = ctl.wn_rad_s;
Kp = 3 * wn^2;
Kd = 3 * wn;
Ki = wn^3;
switch case_def.limit_mode
    case 'datasheet'
        tau_lim = act.max_torque_N_m(:) * case_def.limit_fraction;
    case 'fraction_of_peak'
        tau_lim = case_def.limit_fraction * nominal_peak(model_ctl, Jr, ...
            q_r, qd_r, qdd_r);
    otherwise
        error('closed_loop_sim:limit', 'Unknown limit_mode "%s".', ...
            case_def.limit_mode);
end

force = case_def.force_N(:);
if isempty(case_def.force_window_s)
    f_window = [inf inf];
else
    f_window = case_def.force_window_s / s;
end

%% Noise and velocity filter
sigma = case_def.noise_std_rad;
if sigma > 0
    old_rng = rng;
    rng(ctl.random_seed, 'twister');
    noise = sigma * randn(num_steps, n);
    rng(old_rng);
else
    noise = zeros(num_steps, n);
end
wc = 2 * pi * ctl.velocity_filter_hz * dt;
alpha = wc / (1 + wc);

%% Simulation
q = q_r(1, :)';
qd = qd_r(1, :)';
q_meas_prev = q + noise(1, :)';
qd_est = qd;
ei = zeros(n, 1);
store = unique([1:ctl.store_every:num_steps, num_steps]);
num_store = numel(store);
cl.time_s = t(store);
cl.q = zeros(num_store, n);
cl.q_ref = q_r(store, :);
cl.tau_N_m = zeros(num_store, n);
sat_count = zeros(1, n);
peak_tau = zeros(1, n);
sum_tau2 = zeros(1, n);
peak_power = 0;
energy = 0;
peak_joint_err = 0;
i_store = 1;
for k = 1:num_steps
    % Sensors
    q_meas = q + noise(k, :)';
    if k > 1
        qd_est = qd_est + alpha * ((q_meas - q_meas_prev) / dt - qd_est);
    end
    q_meas_prev = q_meas;

    % Controller
    e = q_r(k, :)' - q_meas;
    ed = qd_r(k, :)' - qd_est;
    [M_c, h_c] = arm_dynamics_terms(model_ctl, q_meas, qd_est);
    v = qdd_r(k, :)' + Kd * ed + Kp * e + Ki * ei;
    tau_cmd = (M_c + Jr) * v + h_c;
    tau = min(max(tau_cmd, -tau_lim), tau_lim);
    sat = abs(tau_cmd) > tau_lim;
    sat_count = sat_count + sat';
    ei = ei + dt * (e .* ~sat);

    % Plant
    if same_model && sigma == 0 && isequal(qd_est, qd)
        M_p = M_c;
        h_p = h_c;
        [~, ~, Jv] = arm_dynamics_terms(model_plant, q, qd);
    else
        [M_p, h_p, Jv] = arm_dynamics_terms(model_plant, q, qd);
    end
    tau_ext = zeros(n, 1);
    if t(k) >= f_window(1) && t(k) < f_window(2)
        tau_ext = Jv' * force;
    end
    qdd = (M_p + Jr) \ (tau + tau_ext - h_p);

    % Bookkeeping (before the state update, so tau and qd belong together)
    peak_tau = max(peak_tau, abs(tau'));
    sum_tau2 = sum_tau2 + tau'.^2;
    power = tau .* qd;
    peak_power = max(peak_power, sum(abs(power)));
    energy = energy + dt * sum(max(power, 0));
    peak_joint_err = max(peak_joint_err, max(abs(q_r(k, :)' - q)));
    if i_store <= num_store && store(i_store) == k
        cl.q(i_store, :) = q';
        cl.tau_N_m(i_store, :) = tau';
        i_store = i_store + 1;
    end

    % Semi-implicit Euler
    qd = qd + dt * qdd;
    q = q + dt * qd;
end

%% TCP error and metrics
T_act = forward_kinematics_tip(cl.q, params);
T_ref = forward_kinematics_tip(cl.q_ref, params);
cl.tcp_error_m = reshape(vecnorm(squeeze(T_act(1:3, 4, :) - ...
    T_ref(1:3, 4, :)), 2, 1), [], 1);
m.rms_tcp_error_m = sqrt(mean(cl.tcp_error_m.^2));
m.peak_tcp_error_m = max(cl.tcp_error_m);
m.peak_joint_error_rad = peak_joint_err;
m.peak_tau_N_m = peak_tau;
m.rms_tau_N_m = sqrt(sum_tau2 / num_steps);
m.tau_limit_N_m = tau_lim';
m.saturated_fraction = sat_count / num_steps;
m.peak_power_W = peak_power;
m.energy_J = energy;
band = ctl.settle_band_m;
m.settle_on_s = NaN;
m.settle_off_s = NaN;
m.peak_tcp_error_force_m = NaN;
if isfinite(f_window(1)) && f_window(1) < t_end
    on = cl.time_s >= f_window(1) & cl.time_s < f_window(2);
    m.peak_tcp_error_force_m = max(cl.tcp_error_m(on));
    m.settle_on_s = settle_time(cl.time_s, cl.tcp_error_m, f_window(1), ...
        f_window(2), band);
    if f_window(2) < t_end
        % Window after removal: as long as the force was applied.
        m.settle_off_s = settle_time(cl.time_s, cl.tcp_error_m, ...
            f_window(2), min(t_end, 2 * f_window(2) - f_window(1)), band);
    end
end
cl.metrics = m;
cl.case_name = case_def.name;
cl.speed_factor = s;
end

function ts = settle_time(t, err, t0, t1, band)
% Time from t0 until err stays within band (up to t1). Inf if it never
% settles inside [t0, t1).
in = t >= t0 & t < t1;
tt = t(in);
ee = err(in);
if isempty(tt)
    ts = NaN;
    return
end
last_out = find(ee > band, 1, 'last');
if isempty(last_out)
    ts = 0;
elseif last_out == numel(ee)
    ts = inf;
else
    ts = tt(last_out + 1) - t0;
end
end

function peak = nominal_peak(model, Jr, q, qd, qdd)
% Peak actuator torque of the reference motion (every 10th step).
peak = zeros(size(q, 2), 1);
for k = 1:10:size(q, 1)
    tau = arm_dynamics_terms(model, q(k, :), qd(k, :), qdd(k, :)) + ...
        Jr * qdd(k, :)';
    peak = max(peak, abs(tau));
end
% Keep a floor so a joint that barely moves is not limited to ~0.
peak = max(peak, 0.05);
end
