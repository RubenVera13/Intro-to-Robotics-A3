function [Q, branch, info] = closed_form_ik(T_target, q4, params)
%CLOSED_FORM_IK Closed-form inverse kinematics by Pieper's method (Craig Ch. 4).
%   [Q, branch, info] = CLOSED_FORM_IK(T_target, q4, params) returns every
%   closed-form solution of the 7R arm for one 4x4 base-to-torch-tip pose
%   T_target, with the redundant arm-twist angle q4 [rad] given.
%
%   Q is 8-by-7 [rad], one solution per row. branch is 8-by-3 with the
%   signs [waist, elbow, wrist] of each row:
%     waist  +1  q1 = atan2(p_wy, p_wx)         (wrist centre in front)
%            -1  q1 = atan2(p_wy, p_wx) + pi    (reach over the back)
%     elbow  +1  q3 = +acos(c3), -1  q3 = -acos(c3)
%     wrist  +1  cos q6 >= 0,    -1  cos q6 <= 0
%   info.cos_q3 is c3 (|c3| <= 1 means the wrist centre lies inside the
%   reachable shell; Craig Sec. 4.2, existence of solutions),
%   info.reachable is |c3| <= 1, and info.wrist_centre_m is p_w (3x1).
%   Rows for an unreachable pose are computed with c3 clipped to +/-1 and
%   are not solutions.
%
%   Why a closed form exists (Pieper, Craig Sec. 4.6): the axes of J5, J6
%   and J7 intersect at the wrist centre W, and the J4 axis also passes
%   through W. W is therefore placed by q1..q3 alone,
%
%       p_w = p_tip - d_tool * z_tool
%       p_w = [cos q1 rho; sin q1 rho; d1 + a2 cos q2 + d4 cos(q2 + q3)],
%       rho = a2 sin q2 + d4 sin(q2 + q3),
%
%   which is solved like a planar two-link arm after the waist angle:
%       c3 = (|p_w - [0 0 d1]|^2 - a2^2 - d4^2) / (2 a2 d4)
%       q2 = atan2(rho, z) - atan2(d4 sin q3, a2 + d4 cos q3).
%   The orientation R_47 = Rz(q4)' * (R_z(q1) R_y(q2) R_y(q3))' * R_tool
%   must equal R_y(q5) R_x(q6) R_z(q7), a Y-X-Z Euler set (Craig Sec.
%   2.8 / 4.7), with
%       q6 = atan2(-r23, +/-sqrt(r21^2 + r22^2)),
%       q5 = atan2(r13 / c6, r33 / c6),  q7 = atan2(r21 / c6, r22 / c6)
%   (q7 is computed from R_x(q6)' R_y(q5)' R_47, which is the same away
%   from the singularity).
%   Four axes (J4..J7) produce three orientation DOF, so one angle is free:
%   q4 parametrises the self-motion of the redundant arm (Craig Sec. 4.4,
%   n > 6). For each q4 there are at most 2 x 2 x 2 = 8 solutions; the
%   joint limits normally leave one. The wrist singularity is cos q6 = 0
%   (J5 and J7 aligned), where only q5 +/- q7 is fixed; there q5 = 0 is
%   returned and q7 takes up the rest.
%
%   The lengths are taken from the modified DH table (d1, a2, d4) and the
%   tool offset, so init_robot_params.m stays the single source of truth;
%   the rotations use the model joint axes Z-Y-Y-Z-Y-X-Z, whose zero pose
%   is the arm straight up. Core MATLAB only.

dh = params.robot.dh_table;
if isempty(dh)
    error('closed_form_ik:noTable', ['params.robot.dh_table is empty: ' ...
        'the joint layout no longer matches the Z-Y-Y-Z-Y-X-Z arm this ' ...
        'closed form was derived for.']);
end
d1 = dh(1, 3);
a2 = dh(3, 1);
d4 = dh(4, 3);
d_tool = params.robot.dh_tool_d_m;

R_tool = T_target(1:3, 1:3);
p_w = T_target(1:3, 4) - d_tool * R_tool(:, 3);
d = p_w - [0; 0; d1];
c3 = (d' * d - a2^2 - d4^2) / (2 * a2 * d4);
info.cos_q3 = c3;
info.reachable = abs(c3) <= 1;
info.wrist_centre_m = p_w;
c3 = max(-1, min(1, c3));

singular_tol = 1e-10;
Q = zeros(8, 7);
branch = zeros(8, 3);
phi = atan2(d(2), d(1));
row = 0;
for s1 = [1, -1]
    q1 = wrap_to_pi(phi + (s1 < 0) * pi);
    rho = d(1) * cos(q1) + d(2) * sin(q1);   % signed horizontal reach
    for s3 = [1, -1]
        q3 = s3 * acos(c3);
        q2 = wrap_to_pi(atan2(rho, d(3)) - ...
            atan2(d4 * sin(q3), a2 + d4 * cos(q3)));
        R_03 = rot_z(q1) * rot_y(q2) * rot_y(q3);
        R_47 = rot_z(q4)' * R_03' * R_tool;
        for s6 = [1, -1]
            c6 = s6 * hypot(R_47(2, 1), R_47(2, 2));
            q6 = atan2(-R_47(2, 3), c6);
            if abs(c6) > singular_tol
                % s6 * r instead of r / c6: same angle, without division.
                q5 = atan2(s6 * R_47(1, 3), s6 * R_47(3, 3));
            else
                q5 = 0;   % wrist singularity: only q5 +/- q7 is fixed
            end
            % q7 from what is left: R_z(q7) = R_x(q6)' R_y(q5)' R_47.
            R_z7 = rot_x(q6)' * rot_y(q5)' * R_47;
            q7 = atan2(R_z7(2, 1), R_z7(1, 1));
            row = row + 1;
            Q(row, :) = [q1, q2, q3, q4, q5, q6, q7];
            branch(row, :) = [s1, s3, s6];
        end
    end
end
end

function a = wrap_to_pi(a)
a = mod(a + pi, 2*pi) - pi;
end

function R = rot_z(a)
R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
end

function R = rot_x(a)
R = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
end

function R = rot_y(a)
R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)];
end
