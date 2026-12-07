# CAD and mass properties

Owner: Member 1 (mechanical design).

Step-by-step SolidWorks instructions (frames, link design, actuator
selection, collision checks, mass-property export, fallback) are in
[`SOLIDWORKS_GUIDE.md`](SOLIDWORKS_GUIDE.md).

## What goes in this folder

- Native CAD source (or a link to the shared CAD document).
- `step/` with one STEP file per link (`link1_waist.step`, …, `torch.step`),
  which the Simscape **File Solid** blocks will use for visuals.
- `step/`: the reference CAD model of 2026-11-29 (assembly and per-link
  STEP files in the global zero pose, in mm, plus the author's notes). See
  [`VALIDATION_2026-11-29.md`](VALIDATION_2026-11-29.md) for what was
  checked and what still has to be fixed in the geometry.
- `step/revB/` and `reference_model/`: reference CAD revision B, rebuilt
  without overlaps or wrist collisions, its build script, and the script
  that writes `mass_properties.csv`. Every change is listed with its
  dimensions in [`GEOMETRY_CHANGES_revB.md`](GEOMETRY_CHANGES_revB.md).
- `step/revC/`: revision C, which adds the selected actuators as separate
  solids in the links (current). The changes and verification are in
  [`GEOMETRY_CHANGES_revC.md`](GEOMETRY_CHANGES_revC.md).
  To rebuild it in SolidWorks (or open the STEP files directly), follow
  [`SOLIDWORKS_REBUILD_revC.md`](SOLIDWORKS_REBUILD_revC.md).
- `mass_properties_solidworks_revC.csv`, the SolidWorks export of rev. C,
  one row per component. With `params.dynamics.source = 'cad'`,
  `matlab/init_robot_params.m` reads it through
  `matlab/import_cad_mass_properties.m`. `mass_properties.csv` is the Open
  CASCADE reference it is checked against, and
  `mass_properties_template.csv` is the empty template.
- `macros/RebuildRevC.bas`, a SolidWorks macro that runs Route A of the rev C
  rebuild (import, CS_LINK, materials, mass export and check); see
  [`macros/README.md`](macros/README.md).
- `macros/ExportLinkMassProperties.bas`, an optional SolidWorks macro that
  appends one CSV row for the open part.
- The completed tables below.

## Frames

Each link's frame must match the rigidBodyTree body frame. At zero joint
angles every link frame is parallel to the base frame (Z up). Its origin is
at that link's joint, and `joint_origins_xyz_m(k+1, :)` is the offset to the
next joint. If the CAD needs different offsets or axes, change
`init_robot_params.m` and the table in `simulink/README.md` in the same
commit.

## Geometry and limits

| k | Joint | Axis | Origin offset from parent [m] | Starting limits [deg] | Path uses [deg] | CAD-confirmed limits [deg] |
|---|---|---|---|---|---|---|
| 1 | j1_waist | Z | [0 0 0.30] | −170 … 170 | −29 … 30 | −170 … 170 |
| 2 | j2_shoulder | Y | [0 0 0] | −90 … 110 | 6 … 38 | −90 … 110 |
| 3 | j3_upper_elbow | Y | [0 0 0.35] | −10 … 150 | 80 … 124 | −10 … 150 |
| 4 | j4_arm_twist | Z | [0 0 0.35] | −180 … 180 | −3 … 14 | −180 … 180 |
| 5 | j5_wrist_inboard | Y | [0 0 0] | −120 … 120 | 30 … 51 | −40 … 120 |
| 6 | j6_wrist_outboard | X | [0 0 0] | −120 … 120 | −9 … 17 | −60 … 60 |
| 7 | j7_tool_interface | Z | [0 0 0] | −180 … 180 | −27 … 20 | −180 … 180 |
| tip | weld_tip (fixed) | | [0 0 0.15] | | | |

The offsets are the kinematic values that revisions B and C were built on.
The confirmed limits are in `params.robot.joint_limits_deg`. Each joint was
swept alone to its limits without interference, in the reference CAD and in
the SolidWorks assembly (`VALIDATION_SOLIDWORKS_revC.md`); the wrist limits
were narrowed where the actuators meet the neighbouring links. Coupled
collisions (for example J2 = 110° with J3 = 130°) exist but are not used by
the path. The IK check flags any joint the path brings within 2° of a limit;
the elbow has the least spare room (124° of 150°, clearance 3.5 mm at 150°).

With the workpiece at x = 0.45 m, the path needs at most about 77% of the
shoulder-to-wrist reach; it was about 92% at x = 0.55 m. If the CAD changes
the link lengths, re-run `tests/run_core_tests.m`, which prints the reach
used, and keep it at or below about 80%.

## Mass properties

The values in use are in `mass_properties_solidworks_revC.csv`; the table
below is the format for entering a new revision. Express every value in the **link frame** defined above. Give the inertia
about the link's **center of mass**, in kg·m². Include motors and the torch
in the links that carry them.

| Body | Mass [kg] | CoM [x y z] m | Ixx | Iyy | Izz | Iyz | Ixz | Ixy | Material / notes |
|---|---|---|---|---|---|---|---|---|---|
| link1_waist | | | | | | | | | |
| link2_shoulder | | | | | | | | | |
| link3_elbow | | | | | | | | | |
| link4_twist | | | | | | | | | |
| link5_wrist_in | | | | | | | | | |
| link6_wrist_out | | | | | | | | | |
| link7_tool | | | | | | | | | |
| torch | | | | | | | | | |

Combine the torch with link 7 in one row (mass, CoM and inertia of the
pair), because `params.dynamics.cad` has one row per link.

### Entering the values

Preferred: fill `CAD/mass_properties.csv` (see `SOLIDWORKS_GUIDE.md`,
sections 7 and 8) and set `params.dynamics.source = 'cad'`. The importer
converts units, flips the SolidWorks product-of-inertia signs, combines
several components per link, and rejects physically impossible values.

Alternatively, enter the arrays directly in `matlab/init_robot_params.m`
(they take precedence over the CSV when non-empty):

```matlab
params.dynamics.source = 'cad';
params.dynamics.cad.mass_kg = [ ... ];            % 7x1
params.dynamics.cad.com_m = [ ... ];              % 7x3, link frame
params.dynamics.cad.inertia_com_kg_m2 = [ ... ];  % 7x6 [Ixx Iyy Izz Iyz Ixz Ixy] about the CoM
```

Products of inertia are **tensor elements** (Ixy = −∫xy dm). Some CAD tools
report the integral without the minus sign; check which convention yours
uses. Enter inertia about the **center of mass**. `link_mass_properties.m`
applies the parallel-axis shift that `rigidBody` needs, while Simscape takes
the CoM values directly. Then run `run('matlab/run_simulation.m')`. The
Simscape model rebuilds itself, and `compare_torques` confirms that both
models still agree.

With `params.dynamics.source = 'placeholder'`, the code falls back to
placeholder parts (aluminium tubes, motor masses of 0.4–2 kg, a 1 kg torch;
13.6 kg in total). Torques from those prove the pipeline works but are
**not** report results. The repository currently uses the SolidWorks rev. C
values (25.73 kg moving mass); see `VALIDATION_SOLIDWORKS_revC.md`.
