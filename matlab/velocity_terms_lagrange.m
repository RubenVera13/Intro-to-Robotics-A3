function V = velocity_terms_lagrange(q, qd, params, mp, h)
%VELOCITY_TERMS_LAGRANGE Coriolis and centrifugal torques from M(q) (Craig 6.9).
%   V = VELOCITY_TERMS_LAGRANGE(q, qd, params, mp) returns the 1x7 vector
%   V(q, qd) [N*m] of the Lagrangian equations of motion
%       tau = M(q) qdd + V(q, qd) + G(q),
%       V_i = sum_jk c_ijk qd_j qd_k,
%       c_ijk = 1/2 (dM_ij/dq_k + dM_ik/dq_j - dM_jk/dq_i)
%   (Christoffel symbols of the first kind). The partial derivatives of
%   M = mass_matrix_lagrange(q) are central differences with step h
%   (default 1e-6 rad), so V agrees with the Newton-Euler V to about 1e-8.
%   This is a teaching cross-check, not a fast routine. Core MATLAB only.

if nargin < 4 || isempty(mp)
    mp = link_mass_properties(params);
end
if nargin < 5 || isempty(h)
    h = 1e-6;
end
q = q(:)';
qd = qd(:);
n = numel(q);
dM = zeros(n, n, n);                  % dM(:,:,k) = dM/dq_k
for k = 1:n
    dq = zeros(1, n);
    dq(k) = h;
    dM(:, :, k) = (mass_matrix_lagrange(q + dq, params, mp) - ...
        mass_matrix_lagrange(q - dq, params, mp)) / (2*h);
end
V = zeros(1, n);
for i = 1:n
    C = zeros(n);                     % C(j,k) = c_ijk
    for j = 1:n
        for k = 1:n
            C(j, k) = 0.5 * (dM(i, j, k) + dM(i, k, j) - dM(j, k, i));
        end
    end
    V(i) = qd' * C * qd;
end
end
