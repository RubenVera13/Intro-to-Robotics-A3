# Rebuilding reference CAD revision C in SolidWorks

This guide rebuilds `CAD/step/revC/` in SolidWorks, one part at a time. It
then assembles the parts on the joint axes, checks the mass properties
against `CAD/mass_properties.csv` and confirms the joint limits with
Interference Detection. Every dimension is the one in
`CAD/GEOMETRY_CHANGES_revC.md` and `CAD/reference_model/build_reference_cad.py`.
General conventions are in `CAD/SOLIDWORKS_GUIDE.md`.

There are two routes:

- **Route A (fast, about 1 hour):** open the revision C STEP files directly
  (section 1). Use this if you only need the parts in SolidWorks for the
  assembly, the drawings and the mass check.
- **Route B (native features, about 4 to 6 hours):** sketch and extrude
  every part (sections 2 to 4). Use this if you want parametric parts that
  you can edit and dimension in drawings.

Both routes continue with the same CS_LINK frames, assembly, mass check and
interference check (sections 5 to 7).

## 1. Route A: open the STEP files

**Automated option:** `CAD/macros/RebuildRevC.bas` does steps 1, 2 and 4
below, section 5 (CS_LINK, material, mass overrides) and the mass check in
section 7.1 in one run. It writes the `.SLDPRT` files, a CSV in the importer
format (`csv_products = 'solidworks'`) and a log with PASS/CHECK per part.
See [`macros/README.md`](macros/README.md). Then continue with section 6.

1. File > Open, file type *STEP AP203/214/242*. Open each file in
   `CAD/step/revC/` **separately**: `base.step`, `link1_waist.step` …
   `link7_tool.step`, `torch.step` and `actuator_J2.step` …
   `actuator_J7.step`.
   - Open the individual files, not `Robot_7DOF_ZeroPose_revC.step`. That
     file is a single compound of 16 solids, so it opens as one multibody
     part with no joints.
   - The files are in millimetres. If SolidWorks asks, choose *mm* as the
     units.
2. Each file opens as an imported body (`Imported1`) **in global zero-pose
   coordinates**. The part origin is the robot base origin, and model Z is
   the robot's vertical axis. Do not move the body.
3. Optional: Insert > FeatureWorks > Recognize Features. This needs the
   FeatureWorks add-in, which is part of SolidWorks Professional and
   Premium. Use *Automatic*, with *Extrude*, *Revolve* and *Volume* features.
   - FeatureWorks turns the imported body into editable extrudes and
     revolves.
   - The cylinders and boxes in this model are usually recognised
     completely.
   - If a feature is not recognised, leave the body imported. The mass
     properties are the same either way.
4. Save each part as `<name>.SLDPRT`, using the same name as the STEP file.
5. Continue with section 5 (CS_LINK, material). Then go on to section 6.

## 2. Route B: modelling rules (read before the first part)

**Use model coordinates as robot coordinates.** In SolidWorks, the Front
Plane is the XY plane and its normal is +Z. So if you sketch on the Front
Plane, or on planes parallel to it, the sketch axes are exactly the robot
X and Y, and the extrude direction is the robot Z. Only the default view
shows Y upward. To see the arm upright:

1. Rotate the view until the arm stands vertically.
2. Open View Orientation (Space bar) and click *Update Standard Views*.
3. Select *Front*.

Every part is modelled **in the global zero pose**, with the part origin at
the robot base origin, exactly as the dimensions in
`GEOMETRY_CHANGES_revC.md` are written. Then every part goes into the
assembly origin-to-origin in the zero pose.

Do **not** sketch on the Top or Right Plane. The vertical sketch axis on the
Top Plane is −Z, so dimensions there come out mirrored. The three feature
types below use only Front-parallel planes.

| Feature | How to build it |
|---|---|
| **Z-axis cylinder or tube** "r (or ro/ri), Z, z0 → z1" | Sketch on the Front Plane: a circle of radius r (for a tube, two concentric circles ro and ri) centred on the given (x, y). Extruded Boss, *From: Offset* = z0 (toward +Z), *Direction 1: Blind* = z1 − z0. |
| **Box** "x a → b, y c → d, z z0 → z1" | Sketch on the Front Plane: a corner rectangle from (a, c) to (b, d). Extruded Boss, *From: Offset* z0, *Blind* z1 − z0. |
| **Y-axis cylinder or tube** "r, Y, at z_c, y0 → y1" | Insert > Reference Geometry > Plane, parallel to the Front Plane at offset z_c (check with Measure that it lies at +z_c). On that plane, sketch a rectangle from (ri, y0) to (ro, y1) (ri = 0 for a solid cylinder) and a **vertical centerline through the origin** (the Y axis). Revolve 360° about the centerline. |
| **X-axis cylinder** "r, X, at W, x0 → x1" | On a Front-parallel plane at z = 1000: a rectangle from (x0, 0) to (x1, r) and a **horizontal centerline through the origin** (the X axis). Revolve 360°. |

Keep *Merge result* checked, so each link is a single body. All dimensions
are in **mm**. Joint points: J1/J2 at z = 300, J3 at z = 650, and the wrist
centre W (J4 to J7) at z = 1000.

Name three reference planes once and reuse them in every part:
`PL_z300`, `PL_z650` and `PL_W` (z = 1000), all parallel to the Front Plane.

## 3. Route B: structural parts (material 6061-T6)

Build the features in the order listed. The order matters only where a cut
appears.

### base.SLDPRT (fixed, not in the CSV)

The base has been unchanged since revision A. The fastest way is to insert
`CAD/step/base.step` as an imported body (route A). If you rebuild it, use
these stacked Z cylinders centred on the origin:

| Feature | Dimensions |
|---|---|
| Foot plate | r 95, z 0 → 18 |
| Four foot features | r 12 at (±70, ±70), z 0 → 8 (as in `base.step`; they do not affect the robot) |
| Step 1 | r 72, z 18 → 30 |
| Neck | r 48, z 30 → 52 |
| Bearing seat | r 62, z 52 → 62 (the link1 turntable sits on it at z = 62) |

### link1_waist.SLDPRT

| # | Feature | Dimensions |
|---|---|---|
| 1 | Turntable, Z cylinder | r 88, z 62 → 80 |
| 2 | Pedestal, box | x −50 → 50, y 5 → 105, z 80 → 222 |
| 3 | Pocket, **Extruded Cut** of a box | x −40 → 40, y 15 → 95, z 80 → 200 (sketch on the Front Plane, *From: Offset* 80, *Blind* 120) |
| 4 | Column, Z tube | 60/50, z 80 → 210 (**after** the pocket, otherwise the pocket would cut the column wall) |
| 5 | Clamp ring, Y tube on `PL_z300` | ro 88, ri 78, y 5 → 40 |

There is no J2 boss any more. The J2 actuator body (Ø155) sits inside the
clamp ring.

### link2_shoulder.SLDPRT

| # | Feature | Dimensions |
|---|---|---|
| 1 | Shoulder boss, Y tube on `PL_z300` | ro 48, ri 30, y −127 → −5 |
| 2 | Upper arm, Z tube | 42/32 centred at **(0, −85)**, z 300 → 650 |
| 3 | Elbow cup, Y tube on `PL_z650` | ro 86, ri 78, y −127 → −90 |
| 4 | **Revolved Cut** for the J3 actuator, on `PL_z650` | rectangle (0, −153.5) → (77.5, −43.5), revolved about the Y centerline |

Cut 4 removes 168.9 cm³ from the top of the arm tube, so that the elbow
actuator is not counted twice. This is the only link in which an actuator
envelope cuts the structure.

### link3_elbow.SLDPRT

| # | Feature | Dimensions |
|---|---|---|
| 1 | Elbow hub, Y tube on `PL_z650` | ro 46, ri 25, y −40 → 40 |
| 2 | Forearm, Z tube | 38/28, z 650 → 835 |
| 3 | J4 housing, Z tube | 38/30, z 835 → 900 |
| 4 | J4 flange, Z tube | 48/30, z 885 → 900 |

### link4_twist.SLDPRT

| # | Feature | Dimensions |
|---|---|---|
| 1 | Twist ring, Z cylinder (solid) | r 40, z 902 → 925 |
| 2 | Bridge, box | x ±20, y −88 → 88, z 902 → 925 |
| 3 | Fork plate −Y, box | x ±20, y −88 → −74, z 925 → 990 |
| 4 | Fork plate +Y, box | x ±20, y 74 → 88, z 925 → 990 |
| 5 | Fork tips, two boxes | x ±16, y −88 → −74 and 74 → 88, z 990 → 1000 |
| 6 | J5 bosses, two Y cylinders on `PL_W` | r 16, y −88 → −74 and 74 → 88 |
| 7 | J5 actuator bracket, box | x ±20, y 88 → 108, z 970 → 1000 |

### link5_wrist_in.SLDPRT

| # | Feature | Dimensions |
|---|---|---|
| 1 | Gimbal ring, Z tube | 60/45, z 992 → 1008 |
| 2 | J5 pivot stubs, two Y cylinders on `PL_W` | r 10, y −72 → −59 and 59 → 72 |

### link6_wrist_out.SLDPRT

| # | Feature | Dimensions |
|---|---|---|
| 1 | J7 housing, Z tube | 32/25, z 970 → 1030 |
| 2 | J6 pivot stubs, two X cylinders on `PL_W` | r 10, x −43 → −31 and 31 → 43 |

### link7_tool.SLDPRT

| # | Feature | Dimensions |
|---|---|---|
| 1 | Shaft, Z cylinder | r 10, z 1032 → 1095 (starts at the J7 output face) |
| 2 | Tool flange, Z cylinder | r 30, z 1095 → 1105 |

### torch.SLDPRT (tool package, belongs to link7)

| # | Feature | Dimensions |
|---|---|---|
| 1 | Body, Z cylinder | r 16, z 1105 → 1128 |
| 2 | Cone | circle r 16 extruded from z 1128, *Blind* 17, **Draft inward 25.20°** (r 16 → 8; tan 25.20° = 8/17) |
| 3 | Nozzle, Z cylinder | r 5, z 1145 → 1150. Its tip is the TCP: add a sketch point `TCP` at (0, 0, 1150). |

The geometry is a placeholder. The 2.25 kg mass (`TOOL_KG`) is applied in
section 5. As Rubén decided on 2026-11-29, the 0.15 m tool offset stays.

## 4. Route B: actuator parts

Each actuator is a **plain solid cylinder** in its own part. Its position
is in global zero-pose coordinates, like the links. It is not part of the
link body.

| Part | Carried by (CS_LINK) | Feature | Dimensions | Envelope source |
|---|---|---|---|---|
| actuator_J2 (FHA-25C-100, brake) | link1_waist (z 300) | Y cylinder on `PL_z300` | r 77.5, y 0 → 110 | Datasheet |
| actuator_J3 (FHA-25C-50, brake) | link2_shoulder (z 300) | Y cylinder on `PL_z650` | r 77.5, y −153.5 → −43.5 | Datasheet |
| actuator_J4 (FHA-11C-100) | link3_elbow (z 650) | Z cylinder | r 30, z 835 → 900 | **Estimated envelope; datasheet drawing not read** |
| actuator_J5 (FHA-11C-100) | link4_twist (z 1000) | Y cylinder on `PL_W` | r 30, y 108 → 173 | **Estimated** |
| actuator_J6 (FHA-11C-100) | link5_wrist_in (z 1000) | X cylinder on `PL_W` | r 30, x −126 → −61 | **Estimated** |
| actuator_J7 (FHA-8C-100) | link6_wrist_out (z 1000) | Z cylinder | r 25, z 970 → 1030 | **Estimated** |

If you later read the real FHA-11C/8C outline drawing, change only these
envelopes. Then re-run the interference checks in section 7, because the
J5/J6 clearances are 1.7 to 2.1 mm.

## 5. CS_LINK, materials and masses (both routes)

**CS_LINK.** In every part, add a sketch point at the frame origin, then
Insert > Reference Geometry > Coordinate System. Select only that point as
the origin and leave the axis selections empty, so that the axes stay
parallel to the part's X, Y and Z. Name it `CS_LINK`.

| Parts | CS_LINK origin [mm] |
|---|---|
| link1_waist, actuator_J2, link2_shoulder, actuator_J3 | (0, 0, 300) |
| link3_elbow, actuator_J4 | (0, 0, 650) |
| link4_twist, actuator_J5, link5_wrist_in, actuator_J6, link6_wrist_out, actuator_J7, link7_tool, torch | (0, 0, 1000) |

An actuator part uses the CS_LINK of the link that **carries** it (link
k−1). That is the frame its CSV row is written in.

**Material and mass.**

- Links 1 to 7: Edit Material > *6061-T6 (SS)*, 2700 kg/m³.
- Actuators and torch: Mass Properties > *Override Mass Properties* > *Override
  mass*. Use the datasheet mass, and leave the centre of mass and the
  inertia free, so that SolidWorks scales the inertia with the mass.
- Alternatively, create a custom material with the density below. That
  gives the same result.

| Part | Mass [kg] | Equivalent density [kg/m³] |
|---|---|---|
| actuator_J2, actuator_J3 | 4.80 | 2312.6 |
| actuator_J4, J5, J6 | 0.62 | 3373.6 |
| actuator_J7 | 0.40 | 3395.3 |
| torch (tool package) | 2.25 | 83 749 (not physical; it only carries the package mass) |

## 6. Assembly `robot_revC.SLDASM`

**Automated option:** `CAD/macros/AssembleRevC.bas` builds this assembly
from the RebuildRevC parts and runs the checks in section 7.2. See
[`macros/README.md`](macros/README.md).

1. **Reference axes.** In each part, add the reference axes for its joints
   (Insert > Reference Geometry > Axis, two points or a cylindrical face).

   | Axis | Line | In parts |
   |---|---|---|
   | `A_J1` | Z through (0, 0, 0) | base, link1 |
   | `A_J2` | Y through (0, 0, 300) | link1, link2 |
   | `A_J3` | Y through (0, 0, 650) | link2, link3 |
   | `A_J4` | Z through (0, 0, 1000) | link3, link4 |
   | `A_J5` | Y through (0, 0, 1000) | link4, link5 |
   | `A_J6` | X through (0, 0, 1000) | link5, link6 |
   | `A_J7` | Z through (0, 0, 1000) | link6, link7 |

   Also add a sketch point `P_Jk` at each joint point.
2. **Insert the base.** Insert `base.SLDPRT` with its origin on the
   assembly origin and leave it fixed.
3. **Joint mates.** For each link k = 1 … 7, mate it to link k−1 (the base
   for k = 1):
   - **Coincident** `A_Jk` ↔ `A_Jk`.
   - **Coincident** `P_Jk` ↔ `P_Jk`. This fixes the axial position.
   - **Angle** 0° between two planes that contain the joint axis, so that
     the joint angle is readable and drivable. Use the *Right Planes* for
     the Z joints (J1, J4, J7) and the *Front Planes* for the Y and X joints
     (J2, J3, J5, J6).
   - After the mates, each link should have exactly one free DOF until
     the angle mate is added. Positive angles follow the right-hand rule
     about +axis. Check this once by setting J2 = +30°: the elbow must
     move toward +X.
4. **Actuators and torch.** Insert them origin-to-origin and give each a
   **Lock** mate to the link that carries it (actuator_Jk to link k−1,
   torch to link7). The actuators then move with the right link.
5. **Zero-pose check.** Tools > Evaluate > Measure from the assembly origin
   to `TCP`. It must read (0, 0, 1150) mm. Also check that no
   CS_LINK origin is off the table in section 5.
6. **Limits.** Turn each angle mate into a *Limit Angle* mate (Advanced
   Mates) with the limits from `params.robot.joint_limits_deg`:

   | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
   |---|---|---|---|---|---|---|
   | ±170 | −90 … 110 | −10 … 150 | ±180 | **−40 … 120** | ±60 | ±180 |

   Limit Angle mates are given as an unsigned angle plus a flip. Check the
   sign of one limit per joint by dragging, using the right-hand rule.
   For checks at fixed angles, it is simpler to keep an ordinary Angle mate
   and create one configuration per pose (section 7).

## 7. Checks

### 7.1 Mass properties against `CAD/mass_properties.csv`

For each part:

1. Open Tools > Evaluate > Mass Properties.
2. Under *Report coordinate values relative to*, choose **CS_LINK**.
3. Under Options, set the units to kg and m.
4. Read the **second** inertia block: *"taken at the centre of mass and
   aligned with the output coordinate system"* (Lxx … Lxy).

Compare with the table below, which is generated from the CSV:

- Masses, CoMs and Lxx/Lyy/Lzz should agree to about 4 significant figures.
- The products are shown **as SolidWorks prints them** (+∫yz dm). The CSV
  stores tensor elements (−∫yz dm), so the CSV signs are the opposite.

| Row (link / component) | Mass [kg] | CoM x, y, z [m] | Lxx, Lyy, Lzz [kg·m²] | Non-zero products, SolidWorks sign [kg·m²] |
|---|---|---|---|---|
| link1_waist / link1_waist | 4.4393 | 0, 0.0229, −0.1512 | 0.03449, 0.03280, 0.01694 | Lyz = +0.003008 |
| link2_shoulder / link2_shoulder | 3.4189 | 0, −0.0796, 0.1097 | 0.05821, 0.05825, 0.007219 | Lyz = −0.005247 |
| link3_elbow / link3_elbow | 2.2961 | 0, 0, 0.0801 | 0.01973, 0.01987, 0.002764 | – |
| link4_twist / link4_twist | 0.8752 | 0, 0.0073, −0.0658 | 0.004253, 0.001060, 0.003588 | Lyz = +0.0003228 |
| link5_wrist_in / link5_wrist_in | 0.2346 | 0, 0, 0 | 0.0003965, 0.0003062, 0.0006925 | – |
| link6_wrist_out / link6_wrist_out | 0.2224 | 0, 0, 0 | 0.0001456, 0.0001722, 0.0001950 | – |
| link7_tool / link7_tool | 0.1298 | 0, 0, 0.0850 | 7.870e−05, 7.870e−05, 3.703e−05 | – |
| link7_tool / torch | 2.2500 | 0, 0, 0.1223 | 0.0003858, 0.0003858, 0.0002555 | – |
| link1_waist / actuator_J2 | 4.8000 | 0, 0.0550, 0 | 0.01205, 0.01442, 0.01205 | – |
| link2_shoulder / actuator_J3 | 4.8000 | 0, −0.0985, 0.3500 | 0.01205, 0.01442, 0.01205 | – |
| link3_elbow / actuator_J4 | 0.6200 | 0, 0, 0.2175 | 0.0003578, 0.0003578, 0.0002790 | – |
| link4_twist / actuator_J5 | 0.6200 | 0, 0.1405, 0 | 0.0003578, 0.0002790, 0.0003578 | – |
| link5_wrist_in / actuator_J6 | 0.6200 | −0.0935, 0, 0 | 0.0002790, 0.0003578, 0.0003578 | – |
| link6_wrist_out / actuator_J7 | 0.4000 | 0, 0, 0 | 0.0001825, 0.0001825, 0.0001250 | – |

Moving mass in total: 25.73 kg (structure 11.62, actuators 11.86, tool
2.25).

**Typical faults:**

- A CoM z of about 0.3, 0.65 or 1.0 m too large: the values are reported
  relative to the part origin, not CS_LINK.
- Masses 1000 times too large: the units are g/mm.
- Link 2 is 0.456 kg too heavy: cut 4 (the J3 actuator envelope) is
  missing.

If you export your own rows from SolidWorks, e.g. with
`CAD/macros/ExportLinkMassProperties.bas`:

1. Paste the products **exactly as printed**.
2. Set `csv_products = 'solidworks'` in the importer, so that it flips the
   sign once.
3. Do not flip them by hand as well.

The committed CSV is in the tensor convention (`csv_products = 'tensor'`).
Keep one convention per file.

### 7.2 Interference Detection at the limits

Create one assembly configuration per pose (ConfigurationManager > Add
Configuration, then set the angle mates). In each one, run Tools >
Evaluate > **Interference Detection**:

- Uncheck *Treat coincidence as interference*.
- Check *Include multibody part interferences*.

Then use Measure to find the minimum distance for the named pair. The
expected results come from the Open CASCADE check in
`CAD/reference_model/collision_check.py`. All other joints are at 0°.

| Configuration | Pose (non-zero joints) | Expected interference | Pair to measure | Expected clearance |
|---|---|---|---|---|
| `Zero` | none | none | – | – |
| `J2_-90`, `J2_110` | J2 = −90°, 110° | none | link2 ↔ link1 | 31.6 mm |
| `J3_150` | J3 = 150° | none | link3 ↔ actuator_J3 | 3.5 mm |
| `J5_-40` | J5 = −40° | none | actuator_J6 ↔ link4 | 1.7 mm |
| `J5_120` | J5 = 120° | none | torch ↔ link4 | 43.8 mm |
| `J6_60` | J6 = 60° | none | link7 ↔ link5 | 5.6 mm |
| `J6_-60` | J6 = −60° | none | link7 flange ↔ actuator_J5 | 2.1 mm |
| `J1`, `J4`, `J7` at their limits | ±170, ±180, ±180 | none | – | – |

**Known coupled collisions (expected, not on the path):**

| Pose | Expected result |
|---|---|
| J5 = 120°, J6 = −60° | link7 touches the J5 bracket on link4. J5 = 100° with J6 = −60° and J5 = 120° with J6 = −45° are clear. |
| J2 = 110°, J3 = 130° | The folded wrist reaches the base. |

If a clearance differs by more than about 0.5 mm, a feature position is
wrong. Compare that part with its table in section 3 or 4. For the
welding path itself, you can drive the angle mates from
`results/joint_motion.*` at a few samples. The Open CASCADE check found
no collision on 116 path poses.

### 7.3 After the checks

1. Export each part as STEP (mm) into `CAD/step/revC/`, overwriting the
   generated files only if you changed something.
2. Re-run `python CAD/reference_model/mass_properties_from_step.py`, or
   enter your exported rows.
3. In MATLAB, run `run('matlab/run_simulation.m')`.
4. Commit the STEP files and the CSV, not the `.SLDPRT`/`.SLDASM` files.
