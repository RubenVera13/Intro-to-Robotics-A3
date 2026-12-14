function ds = design_study(params, path_position_m, R_torch, opts)
%DESIGN_STUDY Sweep of the arm lengths: feasible set F and objective Phi.
%   ds = DESIGN_STUDY(params, path_position_m, R_torch) evaluates the weld
%   path for every combination of upper-arm length (J3 offset,
%   params.design.upper_arm_m) and forearm length (J4 offset,
%   params.design.forearm_m) - the design variables x_d of the course Lesson 10 design loop - and
%   checks each design against the constraints g_i(x_d) <= 0 that the
%   project requirements impose:
%     g1  path solvable by IK inside the joint limits (DLS, dls_ik_pose.m),
%         without a configuration jump (step <= params.checks.max_joint_step_rad)
%     g2  reach ratio <= params.checks.max_reach_ratio
%     g3  smallest singular value of J >= params.checks.min_sigma_warn
%     g4  actuator margins (peak over speed factors, RMS, speed) >=
%         params.dynamics.actuator.safety_factor for the rev. C actuators
%   The objective is the utilisation of the most loaded actuator,
%     Phi(x_d) = max_j max( peak|tau_j| / tau_max,j ,  rms(tau_j) / tau_cont,j )
%   (lower is better; peak over the speed factors, RMS on the nominal
%   path), i.e. the inverse of the smallest peak or RMS torque margin.
%
%   Mass model (first order, not a new CAD revision): the CAD links 2 and
%   3 are stretched along their axis (CoM and second moments along z scale
%   with the length, stretch_link below), and the link's own structure
%   (the CSV row named like the link, without actuators) grows or shrinks
%   in proportion to the length, the difference being added as a uniform
%   rod between the joints (add_rod). Actuators and tool are unchanged.
%   Collision clearance is not re-checked for the swept designs.
%
%   ds.upper_arm_m, ds.forearm_m  swept values
%   ds.data    one row per design, columns ds.columns: lengths, ik_ok,
%              max_step_deg, reach_ratio, sigma_min, margin_peak/rms/speed
%              (worst joint), phi, shoulder_peak_N_m, feasible
%   ds.feasible, ds.phi  the same columns as vectors
%   ds.current_index, ds.best_index (argmin of Phi over F)
%   opts.path_stride overrides params.design.path_stride (tests).
%   Core MATLAB only.

if nargin < 4
    opts = struct();
end
stride = params.design.path_stride;
if isfield(opts, 'path_stride')
    stride = opts.path_stride;
end
Lu_list = params.design.upper_arm_m;
Lf_list = params.design.forearm_m;
if isfield(opts, 'upper_arm_m')
    Lu_list = opts.upper_arm_m;
end
if isfield(opts, 'forearm_m')
    Lf_list = opts.forearm_m;
end

idx = 1:stride:size(path_position_m, 1);
path = path_position_m(idx, :);
dt = params.trajectory.sample_time_s * stride;
a_target = R_torch(:, 3);
act = params.dynamics.actuator;
sf = act.safety_factor;
factors = act.speed_factors(:)';
Jr = act.rotor_inertia_out_kg_m2(:)';
c = params.checks;
mp0 = link_mass_properties(params);
m_struct = structure_mass(params);
L0u = params.robot.joint_origins_xyz_m(3, 3);
L0f = params.robot.joint_origins_xyz_m(4, 3) + ...
    params.robot.joint_origins_xyz_m(5, 3);

num_designs = numel(Lu_list) * numel(Lf_list);
rows = zeros(num_designs, 12);
k = 0;
for iu = 1:numel(Lu_list)
    for jf = 1:numel(Lf_list)
        k = k + 1;
        Lu = Lu_list(iu);
        Lf = Lf_list(jf);
        pd = params;
        pd.robot.joint_origins_xyz_m(3, 3) = Lu;
        pd.robot.joint_origins_xyz_m(4, 3) = Lf - ...
            params.robot.joint_origins_xyz_m(5, 3);
        pd.motion.smoothing_window_samples = 1;
        mp = mp0;
        mp = stretch_link(mp, 2, Lu / L0u);
        mp = stretch_link(mp, 3, Lf / L0f);
        mp = add_rod(mp, 2, m_struct(2) * (Lu / L0u - 1), Lu);
        mp = add_rod(mp, 3, m_struct(3) * (Lf / L0f - 1), Lf);

        reach = check_path_reachability(path, R_torch, pd);
        % g1: IK along the path
        q = zeros(size(path, 1), 7);
        ik_ok = reach.ok;
        q_prev = params.ik.initial_guess_rad;
        for n = 1:size(path, 1)
            if ~ik_ok
                break
            end
            if n == 1
                o = struct('max_iter', 600);
            else
                o = struct();
            end
            [q(n, :), ok] = dls_ik_pose(q_prev, path(n, :), a_target, pd, o);
            ik_ok = ik_ok && ok;
            q_prev = q(n, :);
        end
        if ik_ok
            max_step = max(max(abs(diff(q, 1, 1))));
            motion = compute_joint_derivatives(q, dt, pd);
            tau = rne_torques(motion.q, motion.qd, motion.qdd, pd, mp);
            G = rne_torques(motion.q, zeros(size(q)), zeros(size(q)), ...
                pd, mp);
            peak = zeros(1, 7);
            for s = factors
                tau_s = G + s^2 * (tau - G) + s^2 * motion.qdd .* Jr;
                peak = max(peak, max(abs(tau_s), [], 1));
            end
            rms_act = sqrt(mean((tau + motion.qdd .* Jr).^2, 1));
            peak_rpm = max(factors) * max(abs(motion.qd), [], 1) * 60/(2*pi);
            m_peak = min(act.max_torque_N_m(:)' ./ peak);
            m_rms = min(act.cont_torque_N_m(:)' ./ rms_act);
            m_speed = min(act.max_speed_rpm(:)' ./ peak_rpm);
            sig = inf;
            for n = 1:5:size(q, 1)
                sig = min(sig, min(svd(geometric_jacobian(q(n, :), pd))));
            end
            phi = max([peak ./ act.max_torque_N_m(:)', ...
                rms_act ./ act.cont_torque_N_m(:)']);
            shoulder = peak(2);
        else
            max_step = NaN; sig = NaN; m_peak = NaN; m_rms = NaN;
            m_speed = NaN; phi = NaN; shoulder = NaN;
        end
        feasible = ik_ok && max_step <= c.max_joint_step_rad * stride && ...
            reach.max_reach_ratio <= c.max_reach_ratio && ...
            sig >= c.min_sigma_warn && m_peak >= sf && m_rms >= sf && ...
            m_speed >= sf;
        rows(k, :) = [Lu, Lf, ik_ok, rad2deg(max_step), ...
            reach.max_reach_ratio, sig, m_peak, m_rms, m_speed, phi, ...
            shoulder, feasible];
    end
end
ds.columns = {'upper_arm_m', 'forearm_m', 'ik_ok', 'max_step_deg', ...
    'reach_ratio', 'sigma_min', 'margin_peak', 'margin_rms', ...
    'margin_speed', 'phi', 'shoulder_peak_N_m', 'feasible'};
ds.data = rows;
ds.upper_arm_m = Lu_list;
ds.forearm_m = Lf_list;
ds.feasible = rows(:, 12) == 1;
ds.phi = rows(:, 10);
ds.current_index = find(abs(rows(:, 1) - L0u) < 1e-9 & ...
    abs(rows(:, 2) - L0f) < 1e-9, 1);
phi_f = ds.phi;
phi_f(~ds.feasible) = inf;
[best_phi, ds.best_index] = min(phi_f);
if ~isfinite(best_phi)
    ds.best_index = [];
end
ds.num_feasible = nnz(ds.feasible);
ds.stride = stride;
end

function mp = stretch_link(mp, i, k)
% Stretch link i along its z axis by factor k at constant mass. With the
% second-moment matrix S = integral r r' dm about the CoM, I = tr(S) E - S,
% so S = tr(I)/2 E - I; a stretch z -> k z scales S_zz by k^2 and S_xz,
% S_yz by k, and moves the CoM z by k.
v = mp.inertia_com(i, :);
I = [v(1) v(6) v(5); v(6) v(2) v(4); v(5) v(4) v(3)];
S = trace(I) / 2 * eye(3) - I;
D = diag([1 1 k]);
S = D * S * D;
I = trace(S) * eye(3) - S;
mp.inertia_com(i, :) = [I(1,1) I(2,2) I(3,3) I(2,3) I(1,3) I(1,2)];
mp.com_m(i, 3) = k * mp.com_m(i, 3);
end

function mp = add_rod(mp, i, dm, L)
% Add mass dm (may be negative) as a uniform rod on the link axis from the
% joint (z = 0) to the next joint (z = L), with the parallel-axis theorem.
if dm == 0
    return
end
m = mp.mass_kg(i);
c = mp.com_m(i, :)';
v = mp.inertia_com(i, :);
I = [v(1) v(6) v(5); v(6) v(2) v(4); v(5) v(4) v(3)];
cr = [0; 0; L / 2];
Ir = dm * L^2 / 12 * diag([1 1 0]);
m_new = m + dm;
c_new = (m * c + dm * cr) / m_new;
shift = @(mass, d) mass * ((d' * d) * eye(3) - d * d');
I = I + shift(m, c - c_new) + Ir + shift(dm, cr - c_new);
mp.mass_kg(i) = m_new;
mp.com_m(i, :) = c_new';
mp.inertia_com(i, :) = [I(1,1) I(2,2) I(3,3) I(2,3) I(1,3) I(1,2)];
end

function m = structure_mass(params)
% Mass of each link's own structure (CSV row whose component name equals
% the link name); zero with placeholder mass data.
names = params.robot.body_names;
m = zeros(1, numel(names));
if isfield(params.dynamics.cad, 'components')
    comp = params.dynamics.cad.components;
    for k = 1:numel(names)
        sel = strcmp({comp.link}, names{k}) & ...
            strcmp({comp.component}, names{k});
        m(k) = sum([comp(sel).mass_kg]);
    end
end
end
