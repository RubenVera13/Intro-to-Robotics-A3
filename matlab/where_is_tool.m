function [T_S_T, T_B_W] = where_is_tool(q, params)
%WHERE_IS_TOOL Tool frame relative to the station frame (Craig Sec. 3.9).
%   [T_S_T, T_B_W] = WHERE_IS_TOOL(q, params) evaluates, for each row of
%   the N-by-7 joint matrix q [rad], the WHERE transform equation
%
%       S_T T = inv(B_S T) * B_W T * W_T T                    (Craig 3.18)
%
%   with the standard frames of Craig Sec. 3.8:
%     {B} base frame      = DH frame {0} on the base plate (B_0 T = I);
%     {W} wrist frame     = DH frame {7}; its origin is the wrist centre,
%                           where the axes of J4..J7 meet;
%     {T} tool frame      = the torch tip, W_T T = Trans(z, dh_tool_d_m);
%     {S} station frame   = the centre of the plate's top face,
%                           B_S T = params.environment.T_base_station.
%   B_W T is the concatenation 0_1 T ... 6_7 T of the modified DH table
%   (dh_forward_kinematics.m). The goal frame {G} of a weld sample is the
%   commanded pose relative to {S}, so the TCP error is S_T T vs. S_G T.
%   T_S_T and T_B_W are 4x4xN. Core MATLAB only.

dh = params.robot.dh_table;
if isempty(dh)
    error('where_is_tool:noTable', ...
        'params.robot.dh_table is empty; re-derive the DH table first.');
end
T_W_T = eye(4);
T_W_T(3, 4) = params.robot.dh_tool_d_m;
T_B_S = params.environment.T_base_station;
% Inverse of a homogeneous transform (Craig eq. 2.45): [R' -R'p; 0 1].
R = T_B_S(1:3, 1:3);
p = T_B_S(1:3, 4);
T_S_B = [R', -R' * p; 0 0 0 1];

num_samples = size(q, 1);
T_S_T = zeros(4, 4, num_samples);
T_B_W = zeros(4, 4, num_samples);
for n = 1:num_samples
    T = eye(4);
    for i = 1:size(dh, 1)
        T = T * link_transform(dh(i, 1), dh(i, 2), dh(i, 3), ...
            q(n, i) + dh(i, 4));
    end
    T_B_W(:, :, n) = T;
    T_S_T(:, :, n) = T_S_B * T * T_W_T;
end
end

function T = link_transform(a, alpha, d, theta)
% Craig eq. (3.6), modified DH link transform (i-1)_i T.
ca = cos(alpha); sa = sin(alpha);
ct = cos(theta); st = sin(theta);
T = [ct,     -st,     0,    a
     st*ca,  ct*ca,  -sa,  -sa*d
     st*sa,  ct*sa,   ca,   ca*d
     0,      0,       0,    1];
end
