function cad = import_cad_mass_properties(csv_file, body_names, varargin)
%IMPORT_CAD_MASS_PROPERTIES Read CAD mass properties into params.dynamics.cad.
%   cad = IMPORT_CAD_MASS_PROPERTIES(csv_file, body_names) reads the table
%   in csv_file (see CAD/mass_properties_template.csv) and returns
%     cad.mass_kg             7x1
%     cad.com_m               7x3, link frame
%     cad.inertia_com_kg_m2   7x6, [Ixx Iyy Izz Iyz Ixz Ixy] about the CoM,
%                             products as tensor elements (-integral xy dm)
%     cad.components          struct array, one entry per CSV row (SI,
%                             tensor convention), for the report
%     cad.file                the file that was read
%   in the layout that link_mass_properties.m expects.
%
%   Each CSV row is one component (a link part, a motor, the torch, ...).
%   Rows with the same 'link' value are combined into one rigid body with
%   the parallel-axis theorem, so the torch can be entered as its own row
%   with link = link7_tool. Every row must be expressed in the coordinate
%   system of the link it belongs to (CS_LINK in the SolidWorks guide),
%   with its inertia about its own center of mass and aligned with that
%   coordinate system.
%
%   Name-value options:
%     'Units'    'si'   (kg, m, kg*m^2; default) or
%                'mmgs' (g, mm, g*mm^2, the SolidWorks MMGS template)
%     'Products' 'solidworks' (default): the CSV holds the products as
%                SolidWorks prints them (Lxy = +integral xy dm); their
%                signs are flipped here.
%                'tensor': the CSV already holds tensor elements.
%
%   The function checks every row and every combined link (positive mass,
%   positive-definite inertia, triangle inequality of the principal
%   moments, plausible CoM) and stops with an error that names the row if
%   a value is physically impossible. Core MATLAB only.

opts = parse_options(varargin{:});
rows = read_rows(csv_file);
num_links = numel(body_names);

switch lower(opts.Units)
    case 'si'
        k_mass = 1; k_len = 1; k_inertia = 1;
    case 'mmgs'
        k_mass = 1e-3; k_len = 1e-3; k_inertia = 1e-9;
    otherwise
        error('import_cad_mass_properties:units', ...
            'Units must be ''si'' or ''mmgs''.');
end
switch lower(opts.Products)
    case 'solidworks'
        product_sign = -1;
    case 'tensor'
        product_sign = 1;
    otherwise
        error('import_cad_mass_properties:products', ...
            'Products must be ''solidworks'' or ''tensor''.');
end

components = struct('link', {}, 'component', {}, 'mass_kg', {}, ...
    'com_m', {}, 'inertia_com_kg_m2', {}, 'notes', {});
for r = 1:numel(rows)
    row = rows(r);
    k = find(strcmp(body_names, row.link), 1);
    if isempty(k)
        error('import_cad_mass_properties:link', ['%s, line %d: unknown ' ...
            'link ''%s''. Use one of: %s.'], csv_file, row.line, ...
            row.link, strjoin(body_names, ', '));
    end
    c.link = row.link;
    c.component = row.component;
    c.mass_kg = row.values(1) * k_mass;
    c.com_m = row.values(2:4) * k_len;
    v = row.values(5:10) * k_inertia;           % Ixx Iyy Izz Iyz Ixz Ixy
    v(4:6) = product_sign * v(4:6);
    c.inertia_com_kg_m2 = v;
    c.notes = row.notes;
    % A row may be a point mass (all six inertia values zero), e.g. a
    % datasheet motor mass without geometry; the combined link must still
    % have a positive-definite inertia.
    check_body(c.mass_kg, c.com_m, vec_to_tensor(v), ...
        sprintf('%s, line %d (%s / %s)', csv_file, row.line, c.link, ...
        c.component), all(v == 0));
    components(end+1) = c; %#ok<AGROW>
end

cad.mass_kg = zeros(num_links, 1);
cad.com_m = zeros(num_links, 3);
cad.inertia_com_kg_m2 = zeros(num_links, 6);
missing = {};
for k = 1:num_links
    sel = components(strcmp({components.link}, body_names{k}));
    if isempty(sel)
        missing{end+1} = body_names{k}; %#ok<AGROW>
        continue
    end
    m = sum([sel.mass_kg]);
    com = zeros(1, 3);
    for i = 1:numel(sel)
        com = com + sel(i).mass_kg * sel(i).com_m;
    end
    com = com / m;
    I = zeros(3);
    for i = 1:numel(sel)
        I = I + vec_to_tensor(sel(i).inertia_com_kg_m2) + ...
            shift(sel(i).mass_kg, sel(i).com_m - com);
    end
    check_body(m, com, I, sprintf('combined %s', body_names{k}), false);
    cad.mass_kg(k) = m;
    cad.com_m(k, :) = com;
    cad.inertia_com_kg_m2(k, :) = tensor_to_vec(I);
end
if ~isempty(missing)
    error('import_cad_mass_properties:missing', ...
        '%s has no rows for: %s.', csv_file, strjoin(missing, ', '));
end
cad.components = components;
cad.file = csv_file;
end

function opts = parse_options(varargin)
opts = struct('Units', 'si', 'Products', 'solidworks');
if mod(numel(varargin), 2) ~= 0
    error('import_cad_mass_properties:args', ...
        'Options must be name-value pairs.');
end
for i = 1:2:numel(varargin)
    name = varargin{i};
    match = strcmpi(fieldnames(opts), name);
    if ~any(match)
        error('import_cad_mass_properties:args', ...
            'Unknown option ''%s''.', name);
    end
    f = fieldnames(opts);
    opts.(f{match}) = varargin{i+1};
end
end

function rows = read_rows(csv_file)
% Minimal CSV reader (core MATLAB, no readtable): '#' starts a comment,
% the first non-comment line is the header, fields are comma-separated.
if ~isfile(csv_file)
    error('import_cad_mass_properties:file', ...
        'Mass-properties file not found: %s', csv_file);
end
text = fileread(csv_file);
lines = regexp(text, '\r?\n', 'split');
required = {'link', 'component', 'mass', 'com_x', 'com_y', 'com_z', ...
    'Ixx', 'Iyy', 'Izz', 'Iyz', 'Ixz', 'Ixy'};
header = {};
rows = struct('line', {}, 'link', {}, 'component', {}, 'values', {}, ...
    'notes', {});
for n = 1:numel(lines)
    line = lines{n};
    hash = strfind(line, '#');
    if ~isempty(hash)
        line = line(1:hash(1)-1);
    end
    if isempty(strtrim(line))
        continue
    end
    fields = strtrim(strsplit(line, ','));
    if isempty(header)
        header = fields;
        col = zeros(1, numel(required));
        for j = 1:numel(required)
            hit = find(strcmpi(header, required{j}), 1);
            if isempty(hit)
                error('import_cad_mass_properties:header', ...
                    '%s: header is missing column ''%s''.', csv_file, ...
                    required{j});
            end
            col(j) = hit;
        end
        notes_col = find(strcmpi(header, 'notes'), 1);
        continue
    end
    if numel(fields) < max(col)
        error('import_cad_mass_properties:row', ...
            '%s, line %d: expected %d fields, found %d.', csv_file, n, ...
            numel(header), numel(fields));
    end
    values = str2double(fields(col(3:end)));
    if any(isnan(values))
        error('import_cad_mass_properties:row', ...
            '%s, line %d: a numeric field is empty or not a number.', ...
            csv_file, n);
    end
    r.line = n;
    r.link = fields{col(1)};
    r.component = fields{col(2)};
    r.values = values;
    r.notes = '';
    if ~isempty(notes_col) && numel(fields) >= notes_col
        r.notes = strjoin(fields(notes_col:end), ',');
    end
    rows(end+1) = r; %#ok<AGROW>
end
if isempty(rows)
    error('import_cad_mass_properties:empty', ...
        '%s contains no data rows.', csv_file);
end
end

function check_body(m, com, I, where, point_mass)
% Physical plausibility of one rigid body, in SI units. point_mass = true
% skips the inertia checks (a row with zero inertia).
if ~(m > 0)
    error('import_cad_mass_properties:mass', ...
        '%s: mass must be positive (got %g kg).', where, m);
end
if m > 50
    error('import_cad_mass_properties:units', ['%s: %g kg for one ' ...
        'part is implausible. Was the file written in grams? Use ' ...
        '''Units'',''mmgs''.'], where, m);
end
if norm(com) > 1.0
    error('import_cad_mass_properties:units', ['%s: CoM is %.3g m ' ...
        'from the link origin. Was it written in millimetres? Use ' ...
        '''Units'',''mmgs''.'], where, norm(com));
end
if point_mass
    return
end
e = sort(eig((I + I')/2));
tol = 1e-9 * max(abs(e)) + 1e-15;
if e(1) <= 0
    error('import_cad_mass_properties:inertia', ['%s: inertia about ' ...
        'the CoM is not positive definite (principal moments %s). ' ...
        'Check the product-of-inertia signs and the Products option.'], ...
        where, mat2str(e', 4));
end
if e(1) + e(2) < e(3) - tol
    error('import_cad_mass_properties:inertia', ['%s: principal ' ...
        'moments %s violate the triangle inequality (I1 + I2 >= I3). ' ...
        'Check the product-of-inertia signs and units.'], where, ...
        mat2str(e', 4));
end
end

function S = shift(m, r)
r = r(:);
S = m * ((r'*r)*eye(3) - (r*r'));
end

function v = tensor_to_vec(I)
v = [I(1,1) I(2,2) I(3,3) I(2,3) I(1,3) I(1,2)];
end

function I = vec_to_tensor(v)
I = [v(1) v(6) v(5); v(6) v(2) v(4); v(5) v(4) v(3)];
end
