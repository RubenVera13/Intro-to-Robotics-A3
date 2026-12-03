function coll = check_path_collisions(q, params, stride)
%CHECK_PATH_COLLISIONS Clearance of the arm and torch along the path.
%   coll = CHECK_PATH_COLLISIONS(q, params) checks every pose in q (N-by-7
%   [rad], e.g. project_result.motion.q) for
%     1. contact between the robot solids and the environment: the
%        workpiece plate (params.environment.workpiece_center_m / _size_m),
%        the assumed table under it (table_box_m) and the floor (z = 0);
%     2. a self-collision screen between links that are not neighbours
%        (params.collision.skip_link_pairs lists the pairs left out).
%   coll = CHECK_PATH_COLLISIONS(q, params, stride) checks every stride-th
%   pose (default 1, all poses; the last pose is always included).
%
%   The solids are params.collision.primitives: cylinders and cone frusta
%   that contain the reference CAD rev. C parts. For (1) each solid is
%   sampled on its surface (rings every 10 mm or less, 32 points per ring)
%   and the signed distance of every point to each obstacle box is taken
%   (negative = inside); this is exact to within the ring spacing for these
%   axis-aligned boxes. For (2) the surface points of one solid are tested
%   against the other solid as a full cylinder of its largest radius (and
%   the other way round), so the clearance is accurate to the sampling
%   (a few mm). The solids already contain the CAD parts, so a positive
%   clearance means no contact; a negative one means "check this pose in
%   the CAD" (the reference CAD sweeps are the finer check). The torch
%   nozzle (last 5 mm before the TCP) is not modelled: it is on the weld
%   by definition.
%
%   Output:
%     coll.primitive_names, coll.primitive_link, coll.is_torch   P-by-1
%     coll.obstacle_names                         1-by-O
%     coll.min_clearance_m   P-by-O  smallest clearance over the path
%     coll.min_index         P-by-O  sample index where it occurs
%     coll.min_arm_m, coll.min_torch_m   smallest workpiece/table/floor
%                            clearance of the arm and of the torch, with
%                            .arm_where / .torch_where (text)
%     coll.self_pairs        K-by-2 primitive indices screened
%     coll.self_min_m        K-by-1 smallest clearance per pair
%     coll.self_min_index    K-by-1
%     coll.checks            struct array (name, value, limit, passed)
%     coll.passed            true when every check passes
%   Core MATLAB only.

if nargin < 3 || isempty(stride)
    stride = 1;
end
num_samples = size(q, 1);
samples = unique([1:stride:num_samples, num_samples]);

prims = params.collision.primitives;
P = size(prims, 1);
names = prims(:, 1);
link_of = cell2mat(prims(:, 2));
is_torch = strncmp(names, 'torch', 5);

% Obstacles as axis-aligned boxes [xmin xmax ymin ymax zmin zmax].
c = params.environment.workpiece_center_m;
s = params.environment.workpiece_size_m;
plate = [c(1) - s(1)/2, c(1) + s(1)/2, c(2) - s(2)/2, c(2) + s(2)/2, ...
    c(3) - s(3), c(3)];
big = 1e3;
boxes = [plate; params.environment.table_box_m; ...
    -big big -big big -big 0];
obstacle_names = {'workpiece', 'table', 'floor'};
O = size(boxes, 1);

% Surface sample points of every solid, in its link frame.
pts_local = cell(P, 1);
for i = 1:P
    pts_local{i} = frustum_points(prims{i, 3}, prims{i, 4}, ...
        prims{i, 5}, prims{i, 6});
end

% Self-collision screen pairs.
skip = params.collision.skip_link_pairs;
pairs = zeros(0, 2);
for a = 1:P
    for b = a+1:P
        la = link_of(a);
        lb = link_of(b);
        if la == lb || any(all(sort([la lb]) == sort(skip, 2), 2))
            continue
        end
        pairs(end+1, :) = [a b]; %#ok<AGROW>
    end
end
K = size(pairs, 1);
r_max = max(cell2mat(prims(:, 5)), cell2mat(prims(:, 6)));

min_clear = inf(P, O);
min_idx = zeros(P, O);
self_min = inf(K, 1);
self_idx = zeros(K, 1);
for n = samples
    kin = link_kinematics(q(n, :), params);
    seg0 = zeros(P, 3);
    seg1 = zeros(P, 3);
    pts_world = cell(P, 1);
    for i = 1:P
        T = link_transform(kin, link_of(i));
        pw = (T(1:3, 1:3) * pts_local{i}' + T(1:3, 4))';
        pts_world{i} = pw;
        for o = 1:O
            d = min(box_signed_distance(pw, boxes(o, :)));
            if d < min_clear(i, o)
                min_clear(i, o) = d;
                min_idx(i, o) = n;
            end
        end
        seg0(i, :) = (T(1:3, 1:3) * prims{i, 3}(:) + T(1:3, 4))';
        seg1(i, :) = (T(1:3, 1:3) * prims{i, 4}(:) + T(1:3, 4))';
    end
    for k = 1:K
        a = pairs(k, 1);
        b = pairs(k, 2);
        d = min(min(cylinder_signed_distance(pts_world{a}, seg0(b, :), ...
            seg1(b, :), r_max(b))), min(cylinder_signed_distance( ...
            pts_world{b}, seg0(a, :), seg1(a, :), r_max(a))));
        if d < self_min(k)
            self_min(k) = d;
            self_idx(k) = n;
        end
    end
end

coll.primitive_names = names;
coll.primitive_link = link_of;
coll.is_torch = is_torch;
coll.obstacle_names = obstacle_names;
coll.obstacle_boxes = boxes;
coll.min_clearance_m = min_clear;
coll.min_index = min_idx;
coll.samples_checked = numel(samples);
coll.self_pairs = pairs;
coll.self_min_m = self_min;
coll.self_min_index = self_idx;

[coll.min_arm_m, coll.arm_where] = worst(min_clear(~is_torch, :), ...
    names(~is_torch), obstacle_names);
[coll.min_torch_m, coll.torch_where] = worst(min_clear(is_torch, :), ...
    names(is_torch), obstacle_names);
if K > 0
    [coll.min_self_m, k] = min(self_min);
    coll.self_where = sprintf('%s vs %s', names{pairs(k, 1)}, ...
        names{pairs(k, 2)});
else
    coll.min_self_m = inf;
    coll.self_where = 'no pairs';
end

ch = params.checks;
coll.checks = struct( ...
    'name', {'Arm/actuator clearance to workpiece, table, floor', ...
        'Torch body clearance to workpiece, table, floor', ...
        'Self-collision screen (cylinder envelopes, non-adjacent links)'}, ...
    'value_m', {coll.min_arm_m, coll.min_torch_m, coll.min_self_m}, ...
    'limit_m', {ch.min_clearance_workpiece_m, ch.min_clearance_torch_m, ...
        ch.min_clearance_self_m}, ...
    'where', {coll.arm_where, coll.torch_where, coll.self_where});
for i = 1:numel(coll.checks)
    coll.checks(i).passed = coll.checks(i).value_m >= coll.checks(i).limit_m;
end
coll.passed = all([coll.checks.passed]);
end

function [d, where] = worst(M, row_names, col_names)
if isempty(M)
    d = inf;
    where = 'none';
    return
end
[d, k] = min(M(:));
[r, c] = ind2sub(size(M), k);
where = sprintf('%s vs %s', row_names{r}, col_names{c});
end

function T = link_transform(kin, link)
if link == 0
    T = eye(4);
else
    T = kin.T_link(:, :, link);
end
end

function pts = frustum_points(p0, p1, r0, r1)
% Points on the surface of a cone frustum (cylinder if r0 == r1): rings at
% most 10 mm apart on the side, plus the two end discs.
p0 = p0(:)';
p1 = p1(:)';
L = norm(p1 - p0);
u = (p1 - p0) / L;
% Two unit vectors perpendicular to u.
[~, k] = min(abs(u));
e = zeros(1, 3);
e(k) = 1;
v = cross(u, e);
v = v / norm(v);
w = cross(u, v);
n_ang = 32;
ang = (0:n_ang-1)' * (2*pi/n_ang);
ring = cos(ang) * v + sin(ang) * w;           % n_ang-by-3 unit vectors
n_ring = max(2, ceil(L / 0.010) + 1);
t = linspace(0, 1, n_ring);
pts = zeros(0, 3);
for i = 1:n_ring
    r = r0 + (r1 - r0) * t(i);
    pts = [pts; p0 + t(i) * (p1 - p0) + r * ring]; %#ok<AGROW>
end
% End discs (half and quarter radius rings, and the centres).
for f = [0.25 0.5 0.75]
    pts = [pts; p0 + f * r0 * ring; p1 + f * r1 * ring]; %#ok<AGROW>
end
pts = [pts; p0; p1];
end

function d = box_signed_distance(p, b)
% Signed distance of points p (M-by-3) to the box b; negative inside.
lo = b([1 3 5]);
hi = b([2 4 6]);
outside = max(max(lo - p, p - hi), 0);
d_out = sqrt(sum(outside.^2, 2));
d_in = min(min(p - lo, hi - p), [], 2);
d = d_out;
inside = all(p >= lo & p <= hi, 2);
d(inside) = -d_in(inside);
end

function d = cylinder_signed_distance(p, a0, a1, r)
% Signed distance of points p (M-by-3) to the solid cylinder of radius r
% with axis a0-a1; negative inside.
L = norm(a1 - a0);
u = (a1 - a0) / L;
rel = p - a0;
t = rel * u';                                  % axial coordinate
rho = sqrt(max(sum(rel.^2, 2) - t.^2, 0));     % radial distance
d_ax = max(max(-t, t - L), 0);
d_rad = max(rho - r, 0);
d = sqrt(d_ax.^2 + d_rad.^2);
inside = t >= 0 & t <= L & rho <= r;
d(inside) = -min([r - rho(inside), t(inside), L - t(inside)], [], 2);
end
