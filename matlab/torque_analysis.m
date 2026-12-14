function ta = torque_analysis(project_result, params)
%TORQUE_ANALYSIS Joint-torque and motor-sizing analysis on the CAD mass data.
%   ta = TORQUE_ANALYSIS(project_result, params) analyses the exported
%   (smoothed) motion of generate_welding_ik and returns a struct of
%   numeric results; write_torque_sizing_results.m turns it into tables, CSV files
%   and figures. Core MATLAB only (Newton-Euler, rne_torques.m, which
%   course_analysis.m checks against inverseDynamics), so it also runs
%   without Robotics System Toolbox.
%
%   Two torques are reported per joint:
%     link torque      tau = M(q) qdd + V(q, qd) + G(q), what the rigid-body
%                      model and Simscape compute;
%     actuator torque  tau + J_rotor qdd, adding the reflected rotor inertia
%                      (params.dynamics.actuator.rotor_inertia_out_kg_m2),
%                      as check_actuator_sizing.m does.
%
%   Contents (N samples, 7 joints, S speed factors, C tool cases):
%   ta.status        'PLACEHOLDER', 'PROVISIONAL' or 'REPORT-READY' (see
%                    init_robot_params.m: dynamics.source, cad.report_ready)
%   ta.nominal       nominal path, nominal tool package:
%     .link_N_m, .gravity_N_m, .inertial_N_m (M qdd), .velocity_N_m (V),
%     .dynamic_N_m (M qdd + V), .actuator_N_m          N-by-7
%     .peak_*, .rms_*                                  1-by-7
%     .dynamic_share_at_peak  |tau - G| / |tau| at each joint's peak sample
%     .t_peak_s               time of each joint's peak
%   ta.shapes        names {'plus','circle','star','air'} and, per shape,
%                    duration_s, peak_N_m / rms_N_m / peak_dynamic_N_m /
%                    peak_speed_rad_s (4-by-7), from the nominal case
%   ta.speed         time scaling of the same path: q(t) -> q(s t) gives
%                    qd -> s qd, qdd -> s^2 qdd, so exactly
%                    tau(s) = G + s^2 (M qdd + V). factors (1-by-S),
%                    peak_N_m / rms_N_m / peak_actuator_N_m /
%                    rms_actuator_N_m (S-by-7), peak_speed_rpm (S-by-7)
%   ta.torch         one entry per params.analysis.torch_cases: name,
%                    mass data of link 7, peak/RMS link and actuator torque
%                    per speed factor (S-by-7), static worst (1-by-7)
%   ta.sizing        per tool case (C entries): the check_actuator_sizing
%                    rules (peak over speed factors and static worst vs.
%                    max torque, nominal-path RMS vs. continuous torque,
%                    peak speed at the largest factor vs. max speed, each
%                    with params.dynamics.actuator.safety_factor)

motion = project_result.motion;
time_s = project_result.time_s(:);
q = motion.q;
qd = motion.qd;
qdd = motion.qdd;
[num_samples, num_joints] = size(q);
act = params.dynamics.actuator;
J_rotor = act.rotor_inertia_out_kg_m2(:)';
factors = act.speed_factors(:)';
rms = @(x) sqrt(mean(x.^2, 1));

ta.status = results_status(params);
ta.mass_source = params.dynamics.source;
ta.time_s = time_s;
ta.joint_labels = params.robot.joint_labels;
ta.dt_s = params.trajectory.sample_time_s;

%% Nominal tool package: M qdd + V + G split
cases = params.analysis.torch_cases;
nominal_idx = find(strcmp({cases.name}, params.analysis.nominal_torch_case));
if numel(nominal_idx) ~= 1
    error('torque_analysis:nominal', ['params.analysis.nominal_torch_case ' ...
        'must name exactly one entry of params.analysis.torch_cases.']);
end
params_nom = set_tool_payload(params, cases(nominal_idx));
mp_nom = link_mass_properties(params_nom);
dec = decompose_joint_torques(motion, params_nom, mp_nom);
nom.link_N_m = dec.total_N_m;
nom.gravity_N_m = dec.gravity_N_m;
nom.inertial_N_m = dec.inertial_N_m;
nom.velocity_N_m = dec.velocity_N_m;
nom.dynamic_N_m = dec.inertial_N_m + dec.velocity_N_m;
nom.rotor_N_m = qdd .* J_rotor;
nom.actuator_N_m = nom.link_N_m + nom.rotor_N_m;
[nom.peak_N_m, i_peak] = max(abs(nom.link_N_m), [], 1);
nom.rms_N_m = rms(nom.link_N_m);
nom.peak_gravity_N_m = max(abs(nom.gravity_N_m), [], 1);
nom.rms_gravity_N_m = rms(nom.gravity_N_m);
nom.peak_inertial_N_m = max(abs(nom.inertial_N_m), [], 1);
nom.peak_velocity_N_m = max(abs(nom.velocity_N_m), [], 1);
nom.peak_dynamic_N_m = max(abs(nom.dynamic_N_m), [], 1);
nom.rms_dynamic_N_m = rms(nom.dynamic_N_m);
nom.peak_actuator_N_m = max(abs(nom.actuator_N_m), [], 1);
nom.rms_actuator_N_m = rms(nom.actuator_N_m);
idx = sub2ind(size(nom.link_N_m), i_peak, 1:num_joints);
nom.dynamic_share_at_peak = abs(nom.dynamic_N_m(idx)) ./ ...
    max(abs(nom.link_N_m(idx)), eps);
nom.t_peak_s = time_s(i_peak)';
nom.mass_kg = mp_nom.mass_kg;
nom.total_mass_kg = mp_nom.total_mass_kg;
nom.max_M_asymmetry = dec.max_M_asymmetry;
nom.min_M_eig = dec.min_M_eig;
ta.nominal = nom;

%% Breakdown per shape (nominal case)
shapes = {'plus', 'circle', 'star', 'air'};
labels = cellstr(project_result.segment_label(:));
if numel(labels) ~= num_samples
    error('torque_analysis:labels', ...
        'segment_label must have one entry per sample.');
end
sh.names = shapes;
sh.duration_s = zeros(numel(shapes), 1);
sh.peak_N_m = zeros(numel(shapes), num_joints);
sh.rms_N_m = zeros(numel(shapes), num_joints);
sh.peak_dynamic_N_m = zeros(numel(shapes), num_joints);
sh.peak_actuator_N_m = zeros(numel(shapes), num_joints);
sh.peak_speed_rad_s = zeros(numel(shapes), num_joints);
for i = 1:numel(shapes)
    in = strcmp(labels, shapes{i});
    if ~any(in)
        continue
    end
    sh.duration_s(i) = nnz(in) * ta.dt_s;
    sh.peak_N_m(i, :) = max(abs(nom.link_N_m(in, :)), [], 1);
    sh.rms_N_m(i, :) = rms(nom.link_N_m(in, :));
    sh.peak_dynamic_N_m(i, :) = max(abs(nom.dynamic_N_m(in, :)), [], 1);
    sh.peak_actuator_N_m(i, :) = max(abs(nom.actuator_N_m(in, :)), [], 1);
    sh.peak_speed_rad_s(i, :) = max(abs(qd(in, :)), [], 1);
end
sh.labels = labels;
ta.shapes = sh;

%% Path-speed sensitivity (nominal tool package)
sp.factors = factors;
S = numel(factors);
sp.peak_N_m = zeros(S, num_joints);
sp.rms_N_m = zeros(S, num_joints);
sp.peak_actuator_N_m = zeros(S, num_joints);
sp.rms_actuator_N_m = zeros(S, num_joints);
sp.peak_speed_rpm = zeros(S, num_joints);
sp.duration_s = zeros(S, 1);
for f = 1:S
    s = factors(f);
    tau = nom.gravity_N_m + s^2 * nom.dynamic_N_m;
    tau_act = tau + s^2 * nom.rotor_N_m;
    sp.peak_N_m(f, :) = max(abs(tau), [], 1);
    sp.rms_N_m(f, :) = rms(tau);
    sp.peak_actuator_N_m(f, :) = max(abs(tau_act), [], 1);
    sp.rms_actuator_N_m(f, :) = rms(tau_act);
    sp.peak_speed_rpm(f, :) = s * max(abs(qd), [], 1) * 60/(2*pi);
    sp.duration_s(f) = (time_s(end) - time_s(1)) / s;
end
ta.speed = sp;

%% Tool-package (torch mass) sensitivity
zero7 = zeros(num_samples, num_joints);
torch = struct('name', {}, 'description', {}, 'tool_mass_kg', {}, ...
    'link7_mass_kg', {}, 'link7_com_m', {}, 'link7_inertia_com', {}, ...
    'total_mass_kg', {}, 'peak_N_m', {}, 'rms_N_m', {}, ...
    'peak_actuator_N_m', {}, 'rms_actuator_N_m', {}, ...
    'static_worst_N_m', {}, 'static_worst_q_rad', {});
for c = 1:numel(cases)
    pc = set_tool_payload(params, cases(c));
    mpc = link_mass_properties(pc);
    if c == nominal_idx
        tau1 = nom.link_N_m;
        G = nom.gravity_N_m;
    else
        tau1 = rne_torques(q, qd, qdd, pc, mpc);
        G = rne_torques(q, zero7, zero7, pc, mpc);
    end
    dyn = tau1 - G;
    e.name = cases(c).name;
    e.description = cases(c).description;
    e.tool_mass_kg = cases(c).mass_kg;
    e.link7_mass_kg = mpc.mass_kg(7);
    e.link7_com_m = mpc.com_m(7, :);
    e.link7_inertia_com = mpc.inertia_com(7, :);
    e.total_mass_kg = mpc.total_mass_kg;
    e.peak_N_m = zeros(S, num_joints);
    e.rms_N_m = zeros(S, num_joints);
    e.peak_actuator_N_m = zeros(S, num_joints);
    e.rms_actuator_N_m = zeros(S, num_joints);
    for f = 1:S
        s = factors(f);
        tau = G + s^2 * dyn;
        tau_act = tau + s^2 * nom.rotor_N_m;
        e.peak_N_m(f, :) = max(abs(tau), [], 1);
        e.rms_N_m(f, :) = rms(tau);
        e.peak_actuator_N_m(f, :) = max(abs(tau_act), [], 1);
        e.rms_actuator_N_m(f, :) = rms(tau_act);
    end
    [e.static_worst_N_m, e.static_worst_q_rad] = static_gravity_worst(pc, mpc);
    torch(c) = e; %#ok<AGROW>
end
ta.torch = torch;
ta.nominal_torch_index = nominal_idx;

%% Motor sizing per tool case (rules of check_actuator_sizing.m)
sf = act.safety_factor;
f1 = find(factors == 1, 1);
if isempty(f1)
    error('torque_analysis:speed', 'speed_factors must include 1.');
end
max_t = act.max_torque_N_m(:)';
cont_t = act.cont_torque_N_m(:)';
max_n = act.max_speed_rpm(:)';
peak_speed = max(factors) * max(abs(qd), [], 1) * 60/(2*pi);
sizing = struct('name', {}, 'path_peak_N_m', {}, 'static_worst_N_m', {}, ...
    'path_rms_N_m', {}, 'margin_peak', {}, 'margin_rms', {}, ...
    'margin_speed', {}, 'passed', {}, 'all_passed', {});
for c = 1:numel(torch)
    z.name = torch(c).name;
    z.path_peak_N_m = max(torch(c).peak_actuator_N_m, [], 1);
    z.static_worst_N_m = torch(c).static_worst_N_m;
    z.path_rms_N_m = torch(c).rms_actuator_N_m(f1, :);
    z.margin_peak = max_t ./ max(z.path_peak_N_m, z.static_worst_N_m);
    z.margin_rms = cont_t ./ z.path_rms_N_m;
    z.margin_speed = max_n ./ peak_speed;
    z.passed = z.margin_peak >= sf & z.margin_rms >= sf & ...
        z.margin_speed >= sf;
    z.all_passed = all(z.passed);
    sizing(c) = z; %#ok<AGROW>
end
ta.sizing = sizing;
ta.sizing_peak_speed_rpm = peak_speed;
ta.safety_factor = sf;
end

function status = results_status(params)
if strcmpi(params.dynamics.source, 'placeholder')
    status = 'PLACEHOLDER';
elseif isfield(params.dynamics.cad, 'report_ready') && ...
        params.dynamics.cad.report_ready
    status = 'REPORT-READY';
else
    status = 'PROVISIONAL';
end
end
