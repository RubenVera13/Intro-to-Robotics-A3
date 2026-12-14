# SolidWorks CAD guide (Member 1)

This guide takes the robot from no CAD to report-ready mass properties in
one week (Nov 30 to Dec 6, 2026). It is written for SolidWorks, but every
step has an equivalent in other CAD tools. Read `CAD/README.md` first: it
defines the frames, the joint table, and the tables this guide fills in.

The governing rule: **the CAD must reproduce the kinematic model in
`matlab/init_robot_params.m`, not the other way round.** If a design reason
forces a different dimension or axis, change `init_robot_params.m`, the
table in `CAD/README.md`, and the table in `simulink/README.md` in the same
commit, then re-run `tests/run_core_tests.m`.

## 0. Schedule and deliverables

| Day | Work | Output |
|---|---|---|
| Sun Nov 30 | Skeleton part, coordinate systems, actuator and torch selection | `skeleton.SLDPRT`, actuator table (section 4) |
| Mon Dec 1 | Links 1 to 3 (turret, upper arm, forearm) | 3 parts |
| Tue Dec 2 | Links 4 to 7, torch, assembly in the zero pose | 4 parts, `robot.SLDASM` |
| Wed Dec 3 | Joint-limit mates and collision checks | limits column in `CAD/README.md` |
| Thu Dec 4 | Mass properties into `CAD/mass_properties.csv`, first MATLAB run. **Fallback deadline** (section 9) | first CAD torques |
| Fri Dec 5 | One actuator iteration if a joint is over its rating | updated CSV |
| Sat Dec 6 | STEP export, report images, pull request | `CAD/step/*.step`, PR merged |

## 1. Kinematic reference (what the CAD must match)

At zero joint angles the arm points straight up and every link frame is
parallel to the base frame. Positions in the base frame, zero pose:

| Point | Base-frame position [m] | Joint axis | Link frame that starts here |
|---|---|---|---|
| Base origin (floor of the robot, on the waist axis) | [0 0 0] | | base |
| J1 waist | [0 0 0.30] | Z | `link1_waist` |
| J2 shoulder | [0 0 0.30] | Y | `link2_shoulder` |
| J3 elbow | [0 0 0.65] | Y | `link3_elbow` |
| J4 arm twist | [0 0 1.00] | Z | `link4_twist` |
| J5 wrist inboard | [0 0 1.00] | Y | `link5_wrist_in` |
| J6 wrist outboard | [0 0 1.00] | X | `link6_wrist_out` |
| J7 tool roll | [0 0 1.00] | Z | `link7_tool` |
| Weld tip (TCP) | [0 0 1.15] | | `weld_tip` |

Consequences for the design:

- **J1 and J2 share an origin.** The waist frame sits at shoulder height, so
  the turret geometry of `link1_waist` lies mostly *below* its origin. Its
  CoM will have a negative z in its own frame. That is correct.
- **J4 to J7 share an origin (the wrist center).** The wrist is spherical:
  the Y (J5), X (J6) and Z (J7) axes must intersect at one point. Links 5
  and 6 are therefore yokes or compact housings of zero kinematic length.
- **Any frame may slide along its own joint axis** without changing the
  kinematics, because a translation along an axis commutes with a rotation
  about it. The most useful case is J4: the twist bearing can sit near the
  elbow instead of at the wrist center. For example, with J4 at 0.10 m
  above J3, set `joint_origins_xyz_m(4,:) = [0 0 0.10]` and
  `joint_origins_xyz_m(5,:) = [0 0 0.25]`. The IK and path results do not
  change, but most of the forearm mass then belongs to `link4_twist`, which
  is what the real hardware does. Decide this on Nov 30, before modeling
  link 3, and commit the change together with the parts.
- **The 15° torch tilt is not geometry.** It is the IK target orientation
  (`params.ik.torch_tilt_rad`). Model the torch straight along link 7's +Z,
  with the tip exactly 0.150 m beyond J7.

## 2. SolidWorks setup

1. **Units.** Use the MMGS template if you prefer millimetres. Mass
   properties will be exported in SI anyway (section 7). Never mix unit
   systems within one CSV file.
2. **The axis-convention trap.** SolidWorks shows +Y up (the Top Plane has a
   Y normal). The robot convention is **Z up**. Do not rely on the default
   origin and planes. In every part, create a reference **Coordinate
   System** feature named exactly `CS_LINK` and build the geometry around it:
   - origin: on the link's joint axis, at the joint point from section 1;
   - Z axis: along the arm's "up" direction in the zero pose;
   - X axis: along the base +X (the direction the arm swings to under a
     positive shoulder rotation, toward the workpiece).
   Simplest method: sketch a 3D point at the joint, then Insert > Reference
   Geometry > Coordinate System, and pick an edge or axis for Z and one for
   X. Check that the triad matches the right-hand rule.
3. **Skeleton part (top-down layout).** Make `skeleton.SLDPRT` containing
   only reference geometry: the eight points of section 1, the seven joint
   axes as reference axes, and a coordinate system `CS_BASE` at the base
   origin. Every link part is sized from this skeleton, so changing a link
   length later changes one dimension.
4. **Materials.** Assign a material to every body (for example 6061-T6,
   2.70 g/cm³). A body with no material silently gets the default density
   (1000 kg/m³).
5. **File names.** `link1_waist.SLDPRT` ... `link7_tool.SLDPRT`,
   `torch.SLDPRT`, actuators as `act_j2_<model>.SLDPRT`, and
   `robot.SLDASM`. Keep the native files in a shared drive. Commit only the
   STEP files and the CSV to git (large binary files make merge conflicts
   unresolvable).

## 3. Link-by-link design

The dimensions below give a reasonable first design that respects the
reach and the joint ranges. Replace them freely, but keep the joint points.

| Link | Function | Suggested construction | Design notes |
|---|---|---|---|
| `link1_waist` | Turret rotating about Z; holds the J2 actuator | Ø 140 mm turntable on a cross-roller bearing; a column or two side plates up to the shoulder axis at z = 0.30 m | The J1 actuator housing is fixed to the base (it does not appear in any link). Leave a central cable bore. |
| `link2_shoulder` | Upper arm, J2 to J3, 0.350 m | Rectangular or round aluminium tube between two hubs on the Y axes | **Offset the tube sideways along Y** (see the elbow analysis below). |
| `link3_elbow` | Forearm, J3 to J4 | Tube on the Z axis from the elbow hub to the twist bearing | If J4 moves toward the elbow (section 1), this link becomes a short hub. |
| `link4_twist` | Rotates about the forearm axis; holds the J5 actuator | Tube or housing ending in a fork around the wrist center | The J5 axis (Y) must pass through [0 0 0.35] of `link3_elbow`'s frame. |
| `link5_wrist_in` | Pitch yoke about Y; holds the J6 actuator | U-yoke | Its X axis (J6) must intersect the J5 axis. |
| `link6_wrist_out` | Yaw yoke about X; holds the J7 actuator | U-yoke or compact housing | Watch the clearance to the forearm at ±120°. |
| `link7_tool` | Tool flange rotating about Z, plus the torch | ISO 9409-type flange, torch bracket | Combine flange and torch in the CSV (two rows, same link). TCP exactly 0.150 m from J7. |

### Elbow range: why the upper arm must be offset

The path bends the elbow to 124°, and the starting limit is 150°. At a
bend of θ the two link axes meet at the elbow with an included angle of
180° − θ. A point on the forearm at distance d from the elbow lies at
d·sin(180° − θ) from the upper-arm axis. Two in-line round tubes of radii
r₂ and r₃ therefore clear each other only for

    d ≥ (r₂ + r₃) / sin(180° − θ).

With the placeholder radii (55 mm and 50 mm) and θ = 150°, that is
d ≥ 0.21 m: the tubes would intersect over the first 0.21 m of the
forearm, so 150° is impossible with an in-line design (even 124° needs
d ≥ 0.13 m). The usual solution, used on most collaborative arms, is a
**lateral offset**: run the upper-arm tube beside the forearm, displaced
along the Y axis by at least r₂ + r₃ plus a few millimetres, so that the
two links move in parallel planes and cannot touch at any elbow angle.

This does not change the kinematics, because both shoulder and elbow
rotate about Y: shifting a link's structure along Y slides it along its own
joint axes. It does give `link2_shoulder` a CoM with y ≠ 0 and non-zero
products of inertia, which is precisely why the products must be entered
with the correct sign (section 7). A fork (clevis) at the elbow is the
alternative, but it limits the bend to the angle at which the forearm meets
the fork's root.

## 4. Actuator and torch selection

### Targets

Size from the placeholder results with about 2× margin, then iterate once
with the real masses (Dec 5).

| Joint | Placeholder path peak [N·m] | Placeholder static, arm horizontal [N·m] | Target peak output torque [N·m] |
|---|---|---|---|
| J1 waist | 2.3 | 0 | ≥ 10 (driven by stiffness and availability, not by load) |
| J2 shoulder | 35.6 | 48.4 | **≥ 70** |
| J3 elbow | 17.2 | 19.5 | **≥ 35** |
| J4 twist | < 1 | small | ≥ 5 |
| J5–J7 wrist | < 0.3 | small | ≥ 2 to 5 |

The static column is the gravity torque with the arm fully horizontal
(shoulder at 90°, all other joints at 0), computed from the placeholder
masses. It exceeds the path peak, so a motor that only meets the path peak
cannot lift the arm from an arbitrary pose. Size the shoulder and elbow for
the larger of the two.

### Selection rules

1. **Output-side values.** Compare the joint torques with the torque at the
   gearbox output: motor torque × gear ratio × efficiency. Use the
   datasheet's repeated-peak torque against the peak, and its rated
   (continuous) torque against the RMS torque from `torques.rms_N_m`.
2. **Speed.** The output speed must exceed the largest |q̇| on the path:
   `max(abs(project_result.motion.qd))` (rad/s) × 60/(2π) gives rpm.
3. **Mass from the datasheet.** Record the actuator's mass and, if given,
   its CoM. Model the actuator as a simplified envelope (cylinder with the
   flange pattern) and use Override Mass Properties (section 7) so the CAD
   mass equals the datasheet mass.
4. **Which link carries it.** Each component goes in the row of the link it
   is bolted to. The housing (stator) of actuator k is normally bolted to
   link k−1 and its output flange to link k. Put the whole actuator on the
   housing link unless the datasheet separates the output-side mass. State
   your choice in the `notes` column. (The placeholder model put each motor
   on its own link; the CAD model should follow the hardware.)
5. **Candidate families** (check the current datasheets, do not take these
   as values): integrated strain-wave (harmonic) servo actuators of sizes
   14 to 20 for J2 and J3, quasi-direct-drive planetary actuators with
   ratios of 6 to 10 for J1 and J4, and compact servo or strain-wave units
   of size 8 to 11 for J5 to J7. Typical masses are roughly 0.8 to 1.5 kg in
   the 70 N·m class, 0.5 to 1.0 kg in the 35 N·m class, and 0.2 to 0.4 kg
   for the wrist. If the shoulder actuator is much heavier than 2 kg, revisit
   it: its own mass does not load J2, but the elbow actuator's mass does
   (it sits 0.35 m out).
6. **Torch.** Use a robotic MIG/MAG torch neck plus body from a datasheet
   (about 0.5 to 1.5 kg). The cable hose is not modeled; say so in the
   report's limitations.

Record the selection:

| Joint | Model / part number | Ratio | Peak out [N·m] | Rated out [N·m] | Max speed out [rpm] | Mass [kg] | Bolted to link | Datasheet link |
|---|---|---|---|---|---|---|---|---|
| J1 | | | | | | | base | |
| J2 | | | | | | | link1_waist | |
| J3 | | | | | | | link2_shoulder | |
| J4 | | | | | | | link3_elbow | |
| J5 | | | | | | | link4_twist | |
| J6 | | | | | | | link5_wrist_in | |
| J7 | | | | | | | link6_wrist_out | |
| Torch | | | | | | | link7_tool | |

**Limitation to state in the report:** the rigid-body model omits the
reflected rotor inertia N²·J_rotor of each actuator. For a strain-wave
gear with N = 100 and J_rotor = 1e-5 kg·m², that is 0.1 kg·m² at the joint,
which is comparable to the link inertia. On this slow path the effect is
small, but it is not zero.

## 5. Assembly in the zero pose

1. Insert `skeleton.SLDPRT` first and fix it. Its `CS_BASE` is the world
   frame.
2. Insert each link and mate it in the zero pose: a **coincident mate
   between the link's joint axis and the skeleton's joint axis**, plus an
   angle mate of 0° that you will later suppress to rotate the joint.
   Alternatively mate the link's `CS_LINK` to a coordinate system placed in
   the skeleton (coordinate-system mate), which fixes all six DOF at once.
3. Verify the zero pose: Tools > Evaluate > Measure from `CS_BASE` to the
   tip point of the torch. It must read [0, 0, 1.150] m. Then measure each
   `CS_LINK` origin against section 1.
4. Add the workpiece as a plate whose top surface is at the height of
   `params.environment.workpiece_center_m(3)` = 0.25 m, centered at
   x = 0.45 m, so the collision checks include it.

## 6. Joint limits and collision checks

For each joint k:

1. Suppress its 0° angle mate and add a **Limit Angle mate** (Mate >
   Advanced) with the starting limits from `params.robot.joint_limits_deg`.
2. Put the other joints in the worst case for that joint (usually the arm
   folded toward the obstacle: for the elbow, shoulder at 0°; for the wrist
   joints, the torch pointing back at the forearm).
3. Move Component > Collision Detection, with **Stop at collision** and
   **Dynamic clearance** enabled. Drag the link toward each limit until it
   stops. Read the angle from the angle mate or with Measure.
4. Back off by 3 to 5°, and record that value in the last column of the
   limits table in `CAD/README.md`.
5. For final confirmation at discrete poses, use Tools > Evaluate >
   Interference Detection with "Treat coincidence as interference" off.

Specific checks:

- **Elbow:** must reach at least 130° (124° plus the IK's 2° margin plus
  some room) and should reach 150°. If it cannot, see section 3.
- **Shoulder −90° and 110°:** upper arm and elbow actuator against the
  turret and the base plate.
- **Wrist ±120°:** torch and link 6 against the forearm and link 4.
- **Torch against the workpiece:** the path keeps the tip
  `params.trajectory.clearance_m` = 0.05 m above the plate during lifts.
  Check the torch body (not only the tip) at the 15° tilt.

Then copy the confirmed limits into `params.robot.joint_limits_deg`, set
`params.robot.joint_limits_status = 'confirmed in CAD, <date>'`, and re-run
`run('matlab/run_simulation.m')`. The IK check reports any joint the path
brings within 2° of a limit.

## 7. Mass properties

### Per part (or per sub-assembly)

1. Open the part. Tools > Evaluate > **Mass Properties**.
2. **Report coordinate values relative to: `CS_LINK`.** This is the single
   most important setting. The default (the part origin) gives values in
   the wrong frame without any warning.
3. Options > Use custom settings: mass **kilograms**, length **meters**
   (or keep g and mm and set `csv_units = 'mmgs'`, but use one unit system
   for the whole file). Keep "Include hidden bodies/components" off.
4. For purchased parts (actuators, torch) modeled as envelopes: Override
   Mass Properties > Override mass = datasheet mass, and override the CoM
   if the datasheet gives it. This keeps the CAD mass equal to the real one.
5. The dialog prints three inertia blocks. Copy the **second** one:
   *"Moments of inertia: (kilograms × square meters) taken at the center of
   mass and aligned with the output coordinate system"*: Lxx, Lyy, Lzz,
   Lyz, Lxz, Lxy. Do **not** use the principal axes block (first) or the
   block "taken at the output coordinate system" (third, Ixx...). The
   third is about the frame origin, and `link_mass_properties.m` already
   performs that parallel-axis shift, so using it would apply it twice.
6. Enter the mass, the CoM (X, Y, Z) and the six values in one row of
   `CAD/mass_properties.csv`. Copy the products **exactly as SolidWorks
   prints them**. SolidWorks reports Lxy = +∫xy dm, the robotics tensor
   element is −∫xy dm, and the importer flips the sign
   (`csv_products = 'solidworks'`). Do not flip them by hand as well.

The optional macro `CAD/macros/ExportLinkMassProperties.bas` does steps 1
to 6 in one click and appends the row in SI units. Check its first output
against the dialog before trusting it.

### Which rows to enter

One row per component, all in the coordinate system of the link the
component belongs to. A practical way: make each link a sub-assembly
(structure + actuators bolted to it), put `CS_LINK` in the sub-assembly,
and export one row per link. Link 7 and the torch may be two rows with
`link = link7_tool`; the importer combines them. Fill the `notes` column
with the material or the datasheet part number.

### Sanity checks before running MATLAB

- Total mass is plausible (the placeholder was 13.6 kg; the CAD robot will
  probably be 12 to 20 kg).
- Every CoM lies inside or near its link, between its joint and the next
  joint: in the zero pose, z between 0 and the link length, |x| and |y| of
  a few centimetres (larger |y| on the offset upper arm is expected).
- Each link's diagonal entries are positive and of order m·L²/12
  (for a 3 kg, 0.35 m upper arm: about 0.03 kg·m²).

The importer rejects negative masses, non-positive-definite tensors,
principal moments that violate I₁ + I₂ ≥ I₃ (the usual symptom of a sign or
unit mistake), masses above 50 kg and CoMs more than 1 m from the origin
(the usual symptom of grams or millimetres read as SI).

## 8. Entering the values in MATLAB

```matlab
% 1. Create the data file from the template (once).
copyfile('CAD/mass_properties_template.csv', 'CAD/mass_properties.csv');
% ... fill it in, remove the '#' in front of the data rows ...

% 2. Check the file on its own (no toolbox needed).
addpath('matlab');
params = init_robot_params();
cad = import_cad_mass_properties(params.dynamics.cad.csv_file, ...
    params.robot.body_names, 'Units', params.dynamics.cad.csv_units, ...
    'Products', params.dynamics.cad.csv_products);
disp(table(params.robot.body_names', cad.mass_kg, cad.com_m, ...
    'VariableNames', {'link', 'mass_kg', 'com_m'}));
fprintf('Total mass: %.2f kg\n', sum(cad.mass_kg));
```

3. In `matlab/init_robot_params.m`, set `params.dynamics.source = 'cad';`
   (and `csv_units = 'mmgs'` if the file is in g and mm). Leave the three
   `params.dynamics.cad.*` arrays empty: they are filled from the CSV.
   Set `params.robot.inertial_properties_status` to say where the values
   came from.
4. Run `run('tests/run_dynamics_tests.m')`, then
   `run('matlab/run_simulation.m')`. The Simscape model rebuilds itself, and
   `compare_torques` must still pass.
5. Compare `torques.peak_abs_N_m` and `torques.rms_N_m` with the actuator
   table. Also compute the static worst case:

```matlab
robot = build_welding_robot(params);
q_h = zeros(1, 7); q_h(2) = pi/2;          % arm fully horizontal
tau_static = inverseDynamics(robot, q_h);  % gravity torques [N*m]
fprintf('Static horizontal: shoulder %.1f N*m, elbow %.1f N*m\n', ...
    abs(tau_static(2)), abs(tau_static(3)));
```

If a joint's peak exceeds about two thirds of its actuator's repeated-peak
torque, or its RMS exceeds the rated torque, select the next size, update
the CSV, and re-run (the Dec 5 iteration).

Commit `CAD/mass_properties.csv` and the edited `init_robot_params.m`
together. From that commit on, the torques are CAD-based. They become
report results only after the limits are confirmed and the torque and sizing
analysis is run.

## 9. Fallback (decide on Thu Dec 4)

If the detailed CAD is not complete by Dec 4, do not let it block the
torque analysis:

1. **Primitive CAD.** Model each link in SolidWorks from extrusions and
   revolves only (tube, two hub cylinders, envelope actuators with
   overridden datasheet masses). This takes about half a day, still gives
   correct frames and mass properties, and still supports the collision
   checks. Continue with section 7 unchanged.
2. **Last resort, no CAD mass data.** Keep `source = 'placeholder'` but
   replace `params.dynamics.motor_mass_kg` and `params.dynamics.torch_mass_kg`
   with the datasheet masses of the selected actuators and torch. The
   actuators dominate the mass of a robot this size, so this captures most
   of the effect. Label the results "simplified geometry, datasheet
   masses" in the report.

## 10. Exports for Simscape and the report

- **STEP per link:** File > Save As > STEP AP214, Options > Output
  coordinate system = `CS_LINK`, units metres. Save as
  `CAD/step/link1_waist.step` ... `link7_tool.step` (the torch may be its
  own `torch.step`, exported in `link7_tool`'s frame). Keep each file
  under about 5 MB (suppress fillets, threads, and fastener detail). These
  can later replace the placeholder visuals in Simscape **File Solid**
  blocks; set those blocks to visual only and keep the inertia from the
  CSV, so the two models stay identical.
- **Report images:** an isometric view in the zero pose, the pose at the
  start of each weld shape, an exploded view with labels, and a view with
  the `CS_LINK` triads shown.

## 11. Common errors that make the torques wrong

| Error | Symptom | Prevention |
|---|---|---|
| Mass properties relative to the part origin instead of `CS_LINK` | CoM tens of cm off; shoulder torque far too large or too small | Always select the output coordinate system (section 7) |
| Y-up part frame | Gravity torque appears on the wrong joint; z and y swapped in the CoM | Build every part around `CS_LINK` with Z up |
| Inertia "at the output coordinate system" block | Inertia far too large; parallel-axis shift applied twice | Copy the block "taken at the center of mass" |
| Products flipped twice, or not at all | Importer error (triangle inequality) or wrong off-axis torques | Copy as printed; let `csv_products = 'solidworks'` flip them |
| Grams or millimetres read as SI | Importer error (mass > 50 kg or CoM > 1 m) | One unit system per file; set `csv_units` |
| Default density on unassigned bodies | Links lighter than expected | Assign a material to every body |
| Actuator modeled as solid aluminium | Mass several times too large or too small | Override with the datasheet mass |
| Actuator assigned to the wrong link | Torque shifted between adjacent joints | Assign each component to the link it is bolted to |
| Torch tip not at 0.150 m | Simscape tip error exceeds 1 mm | Measure the TCP in the assembly (section 5) |
