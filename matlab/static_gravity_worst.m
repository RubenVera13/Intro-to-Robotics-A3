function [static_tau, q_worst] = static_gravity_worst(params, mp)
%STATIC_GRAVITY_WORST Largest gravity torque per joint over the joint space.
%   [static_tau, q_worst] = STATIC_GRAVITY_WORST(params, mp) evaluates the
%   gravity torque G(q) (rne_torques.m with qd = qdd = 0) on a grid of
%   poses inside params.robot.joint_limits_deg and returns, per joint, the
%   largest |G_j| (1x7, N*m) and the pose where it occurs (7x7 [rad], row
%   j for joint j). The arm must be able to hold itself in any pose, not
%   only on the welding path.
%
%   Grid: shoulder every 15 deg plus 0/90 deg and the limits, elbow every
%   20 deg plus 0 and the limits, twist {0, 90} deg, wrist inboard every
%   30 deg plus +/-90, wrist outboard {lower, 0, upper}. The waist and tool
%   roll do not change the gravity torques' magnitudes (vertical waist
%   axis; tool roll only rotates link 7 about its own symmetry axis), and
%   twist angles beyond 90 deg mirror the ones in the grid. mp defaults to
%   link_mass_properties(params). Core MATLAB only.

if nargin < 2 || isempty(mp)
    mp = link_mass_properties(params);
end
lim = params.robot.joint_limits_deg;
q2 = unique([lim(2,1):15:lim(2,2), 0, 90, lim(2,2)]);
q3 = unique([lim(3,1):20:lim(3,2), 0, lim(3,2)]);
q4 = [0 90];
q5 = unique([lim(5,1):30:lim(5,2), -90, 90]);
q5 = q5(q5 >= lim(5,1) & q5 <= lim(5,2));
q6 = unique([lim(6,1), 0, lim(6,2)]);
[g2, g3, g4, g5, g6] = ndgrid(q2, q3, q4, q5, q6);
n = numel(g2);
Q = deg2rad([zeros(n, 1), g2(:), g3(:), g4(:), g5(:), g6(:), zeros(n, 1)]);
G = abs(rne_torques(Q, zeros(n, 7), zeros(n, 7), params, mp));
[static_tau, idx] = max(G, [], 1);
q_worst = Q(idx, :);
end
