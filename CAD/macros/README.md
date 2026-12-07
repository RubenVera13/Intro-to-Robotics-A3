# SolidWorks macros

| Macro | What it does |
|---|---|
| `RebuildRevC.bas` | Route A of [`../SOLIDWORKS_REBUILD_revC.md`](../SOLIDWORKS_REBUILD_revC.md) in one run: imports the 15 rev C STEP parts, adds `CS_LINK`, sets 6061-T6 or the mass override, saves the `.SLDPRT` files, and exports and checks the mass properties. |
| `BuildLink1Native.bas` | Builds `link1_waist.SLDPRT` from native features (no STEP import), checks volume, mass and CoM, and saves it. Use it when the STEP import of link1 comes out heavy. |
| `AssembleRevC.bas` | Guide sections 6 and 7.2 in one run: joint axes in the parts, `robot_revC.SLDASM` with all mates, then every pose of table 7.2 with Interference Detection and the minimum clearance, checked against the Open CASCADE values. |
| `ExportLinkMassProperties.bas` | Appends one CSV row for the open part (manual route). |

## RebuildRevC: what it automates and what stays manual

Automated (guide sections 1, 5 and 7.1):

1. Opens each per-part STEP file in `CAD/step/revC/` separately: `base`,
   `link1_waist` … `link7_tool`, `torch`, `actuator_J2` … `actuator_J7`.
   It never opens `Robot_7DOF_ZeroPose_revC.step`. The bodies are not
   moved.
2. Adds a 3D-sketch point `CS_LINK_origin` and a coordinate system
   `CS_LINK` on that point only, at (0, 0, 300), (0, 0, 650) or
   (0, 0, 1000) mm as in section 5. It then reads `CS_LINK` back and checks
   that the origin is right and the axes are parallel to the part axes.
3. Links 1 to 7: *6061-T6 (SS)*, then it checks that the density is
   2700 kg/m³. Actuators and torch: *Override mass* only (J2/J3 4.80 kg,
   J4–J6 0.62 kg, J7 0.40 kg, torch 2.25 kg). CoM and inertia are not
   overridden. The override API differs between versions, so the macro
   tries `IMassPropertyOverrideOptions` and then the legacy `IMassProperty`,
   and checks the result. If neither works, the CSV row is still correct:
   the measured mass and inertia are scaled to the datasheet mass, which is
   what Override Mass does with CoM and inertia left free. The log then
   says to set the override by hand, which matters only for the assembly.
4. Saves `<name>.SLDPRT` in the output folder.
5. Measures each part relative to `CS_LINK` in kg and m (inertia about the
   CoM, aligned with `CS_LINK`). It measures in the part frame and shifts
   the CoM by the `CS_LINK` origin, which is exact because step 2 checked
   that the axes are parallel. `IMassProperty2.SetCoordinateSystem` fails
   in SOLIDWORKS 2026, so it is not used. It then compares every value with
   `CAD/mass_properties.csv`. A part is PASS if the mass is within 0.5 %,
   the CoM within 0.5 mm, the moments within 1 %, and the products within
   1 % of the largest moment, with the opposite sign to the CSV (the CSV
   holds tensor elements). The log names any value that differs. It also
   flags a CoM z that is off by exactly the `CS_LINK` height and a product
   whose sign is flipped.

Manual, or with `AssembleRevC` (guide sections 6 and 7.2): reference axes,
the assembly and its mates, and Interference Detection.

## Run it

1. **Before the first run**, in SolidWorks:
   - Tools > Options > System Options > Import: uncheck **Enable 3D
     Interconnect**, so that each STEP opens as an ordinary imported body
     (`Imported1`). The masses are the same either way, but the guide
     assumes imported bodies.
   - Tools > Options > System Options > Default Templates: select **Always
     use these default document templates**, so that the import does not
     stop to ask for a part template.
   - Close all open documents.
2. Tools > Macro > New. Save it as `CAD\macros\RebuildRevC.swp` in your
   clone. In that folder the macro finds `CAD\step\revC` on its own.
3. In the VBA editor: File > Import File > `CAD\macros\RebuildRevC.bas`.
   Delete the empty `Module1` that SolidWorks created, then save
   (Ctrl+S) and close the editor.
4. Tools > Macro > Run > `RebuildRevC.swp` (choose `RebuildRevC.main` if
   asked).
5. Confirm the two folders it asks for:
   - STEP folder, by default `<repo>\CAD\step\revC`;
   - output folder, by default `<repo>\CAD\solidworks\revC`. This folder is
     in `.gitignore`.

   If SolidWorks asks to run Import Diagnostics, answer **No**.
6. It takes one to three minutes. At the end a message shows PASS, CHECK
   and FAIL counts and the total moving mass (25.73 kg expected).

Output, in the output folder:

| File | Content |
|---|---|
| `*.SLDPRT` (15) | The parts, ready for the assembly in guide section 6. |
| `mass_properties_sw_revC.csv` | 14 rows (no base) in the importer format: SI units, products **as SolidWorks prints them**. |
| `rebuild_log_revC.txt` | Every step, every measured value, and the PASS/CHECK/FAIL reason per part. |

## If a part is CHECK or FAIL

- A line starting with `MANUAL:` means the macro could not apply that step
  through the API. For example, older SolidWorks versions have no mass
  override in the API, or the material name differs in a localized
  material library. Do that step by hand in the part (the line says what),
  save it, and run the macro again. It reopens the saved parts instead of
  re-importing them, so earlier work is kept.
- If `CS_LINK` is in the wrong place, delete `CS_LINK` and
  `CS_LINK_origin` from that part and run the macro again.
- A part that is much too heavy, with a CoM that is off as well, usually
  means SolidWorks read an invalid STEP B-rep and filled holes or voids.
  Check the file with `python CAD/reference_model/check_step.py` (Open
  CASCADE validity check), and regenerate it with `build_reference_cad.py`,
  which checks every file after writing it. Then delete that `.SLDPRT` and
  run the macro again. This happened to `link1_waist` until 2026-12-06.
- To start over, set `OVERWRITE_PARTS = True` at the top of the module, or
  delete the output folder.
- Verify one part by hand once: Tools > Evaluate > Mass Properties,
  *Report coordinate values relative to* `CS_LINK`, units kg and m, and
  the second inertia block. It must match the CSV row. If it doesn't, trust
  the dialog and report it.

## Using the exported CSV

Do **not** overwrite `CAD/mass_properties.csv` with it. That file is the
reference in the tensor convention. To run the model on the SolidWorks
values, point the importer at the new file in `matlab/init_robot_params.m`:

```matlab
params.dynamics.cad.csv_file = fullfile(fileparts(mfilename('fullpath')), ...
    '..', 'CAD', 'solidworks', 'revC', 'mass_properties_sw_revC.csv');
params.dynamics.cad.csv_units = 'si';
params.dynamics.cad.csv_products = 'solidworks';   % flips the signs once
```

Keep the products exactly as written. Do not flip them by hand as well. If
the run is a report result, copy the CSV under `CAD/` with a dated name,
commit it, and change `csv_file` to that path.

## BuildLink1Native: native link1_waist

SolidWorks 2026 misreads `link1_waist.step`: it fills the clamp-ring bore
and imports the pocket void as a second body. This macro builds the same
solid from native boss extrusions instead (guide section 3; figure in
`CAD/revC/link1_waist_native_rebuild.png` in the project files). Each one
is a mid-plane extrusion of a single closed contour from an offset plane,
so no extrude direction can be wrong. The pedestal walls are four
rectangles, and the column and clamp ring are each two half-annuli. It
checks the cumulative volume after each feature (437.91, 869.91 after the
walls, 1089.91, 1480.88, 1644.17 cm³), then the mass (4.4393 kg) and the
CoM (0, 22.91, 148.83) mm, and saves `link1_waist.SLDPRT`.

1. Tools > Macro > New, save as `CAD\macros\BuildLink1Native.swp`.
   File > Import File > `BuildLink1Native.bas`, delete `Module1`, save.
2. Run it and accept the output folder (`<repo>\CAD\solidworks\revC`).
   If `link1_waist.SLDPRT` exists there, it asks before replacing it.
3. The final message lists each feature's volume against the expected
   value. If one doesn't match, the macro stops at that feature.
4. Run `RebuildRevC`. It opens the native part, adds `CS_LINK` and
   exports the row. The total moving mass should be 25.73 kg.

## AssembleRevC: assembly and interference checks

Run it after RebuildRevC has passed. It works on the 15 `.SLDPRT` files in
`CAD\solidworks\revC` and needs nothing else.

1. Close all documents. Check that Tools > Options > Default Templates has
   an assembly template.
2. Tools > Macro > New, save as `CAD\macros\AssembleRevC.swp`, File >
   Import File > `CAD\macros\AssembleRevC.bas`, delete `Module1`, save,
   close the editor.
3. Tools > Macro > Run > `AssembleRevC.swp`, confirm the folder
   (default `<repo>\CAD\solidworks\revC`).
4. It takes a few minutes (the clearances are measured face by face).

What it does:

| Step | Detail |
|---|---|
| Parts | Adds `PL_Z300`, `PL_Z650`, `PL_Z1000` (offset planes) and `A_J1` … `A_J7` as plane intersections in the two parts of each joint, reads each axis back (direction and joint point) and saves the part. A second run only checks them. |
| Assembly | Inserts all parts at the assembly origin (base fixed). Joint k: Coincident `A_Jk`, Coincident of the plane normal to the axis, and an Angle mate named `Jk angle` between two planes parallel to the axis. Actuators and torch: three Coincident plane mates to their carrier (a lock). Checks that every part is still at the identity transform and that J2 = +30° moves the elbow to x = +175 mm. |
| Poses | The 12 poses of table 7.2 plus the two known coupled collisions. Each joint angle is read back from the part transforms (an angle mate is unsigned, so value and flip are searched until the signed angle is right). Then Interference Detection (coincidence not counted, multibody included) and the minimum clearance of the named pair. PASS: interference as expected and clearance within 0.5 mm. The assembly returns to the zero pose after each pose. |

Output in the same folder: `robot_revC.SLDASM` (saved at the zero pose)
and `assemble_log_revC.txt` with every step and a PASS/CHECK summary per
pose. The poses are applied one at a time in the active configuration, so
no pose configurations are created. To show a pose, edit the value of the
`Jk angle` mate.
