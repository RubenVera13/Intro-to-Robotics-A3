function params = set_tool_payload(params, tool_case)
%SET_TOOL_PAYLOAD Replace the tool package on link 7 for a sensitivity case.
%   params = SET_TOOL_PAYLOAD(params, tool_case) returns a copy of params
%   in which the 'torch' component of link 7 (CAD/mass_properties.csv) is
%   replaced by the tool package described in tool_case, one entry of
%   params.analysis.torch_cases:
%     tool_case.mass_kg       tool package mass [kg]
%     tool_case.com_z_m       CoM on the J7 axis in the link 7 frame [m];
%                             [] keeps the CSV CoM
%     tool_case.rod_length_m  [] scales the CSV inertia with the mass (same
%                             geometry, different density); otherwise the
%                             tool is a uniform slender rod of this length
%                             along the J7 axis, centred on com_z_m
%   Link 7 is then recombined from all its CSV components with the
%   parallel-axis theorem, as import_cad_mass_properties.m does, and
%   params.dynamics.cad.mass_kg / com_m / inertia_com_kg_m2 (row 7) are
%   overwritten. Only mass data change: the kinematics and the 0.15 m TCP
%   stay the same. Products of inertia are tensor elements. Core MATLAB.
%
%   With params.dynamics.source = 'placeholder' only torch_mass_kg is set
%   (the placeholder torch is a cylinder up to the tip).

if strcmpi(params.dynamics.source, 'placeholder')
    params.dynamics.torch_mass_kg = tool_case.mass_kg;
    return
end

comps = params.dynamics.cad.components;
link7 = params.robot.body_names{end};
on7 = find(strcmp({comps.link}, link7));
is_torch = strcmp({comps(on7).component}, 'torch');
if nnz(is_torch) ~= 1
    error('set_tool_payload:noTorch', ['Expected exactly one ''torch'' ' ...
        'component on %s in %s.'], link7, params.dynamics.cad.csv_file);
end
torch = comps(on7(is_torch));

m_new = tool_case.mass_kg;
if m_new <= 0
    error('set_tool_payload:mass', 'Tool mass must be positive.');
end
c_new = torch.com_m;
if isfield(tool_case, 'com_z_m') && ~isempty(tool_case.com_z_m)
    c_new = [0 0 tool_case.com_z_m];
end
if isfield(tool_case, 'rod_length_m') && ~isempty(tool_case.rod_length_m)
    L = tool_case.rod_length_m;
    I_t = m_new * L^2 / 12;            % slender rod about its CoM
    I_new = diag([I_t, I_t, 0]);
    % A small axial term keeps the tensor positive definite (rod radius
    % about 20 mm, like the torch body).
    I_new(3, 3) = m_new * 0.020^2 / 2;
else
    I_new = vec_to_tensor(torch.inertia_com_kg_m2) * (m_new / torch.mass_kg);
end

% Recombine link 7: every component except the old torch, plus the new one.
masses = [];
coms = zeros(0, 3);
inertias = zeros(3, 3, 0);
for i = on7
    if strcmp(comps(i).component, 'torch')
        continue
    end
    masses(end+1) = comps(i).mass_kg; %#ok<AGROW>
    coms(end+1, :) = comps(i).com_m; %#ok<AGROW>
    inertias(:, :, end+1) = vec_to_tensor(comps(i).inertia_com_kg_m2); %#ok<AGROW>
end
masses(end+1) = m_new;
coms(end+1, :) = c_new;
inertias(:, :, end+1) = I_new;

m = sum(masses);
c = (masses * coms) / m;
I = zeros(3);
for i = 1:numel(masses)
    r = (coms(i, :) - c)';
    I = I + inertias(:, :, i) + masses(i) * ((r'*r)*eye(3) - r*r');
end

params.dynamics.cad.mass_kg(7) = m;
params.dynamics.cad.com_m(7, :) = c;
params.dynamics.cad.inertia_com_kg_m2(7, :) = ...
    [I(1,1) I(2,2) I(3,3) I(2,3) I(1,3) I(1,2)];
params.dynamics.torch_mass_kg = m_new;
end

function I = vec_to_tensor(v)
I = [v(1) v(6) v(5); v(6) v(2) v(4); v(5) v(4) v(3)];
end
