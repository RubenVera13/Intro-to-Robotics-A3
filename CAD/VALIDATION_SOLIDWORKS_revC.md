# SolidWorks rebuild of revision C: validation (2026-12-07)

Rebuilt in SOLIDWORKS 2026 (34.5.2) by Route A (STEP import). Link1 was
modelled by hand because its STEP import came out heavy. The macros used
are `CAD/macros/RebuildRevC.bas` and `CAD/macros/AssembleRevC.bas`; the
logs are kept locally in `CAD/solidworks/revC/`, which is not committed.

## Mass properties

`CAD/mass_properties_solidworks_revC.csv` is the RebuildRevC export, with
products as SolidWorks prints them (`csv_products = 'solidworks'`). All 15
parts PASS against the Open CASCADE reference `CAD/mass_properties.csv`.

Largest deviation over the 14 rows, with the SolidWorks products sign-flipped:

| Quantity | Largest deviation | Row |
|---|---|---|
| Mass | 0.0009 % | link3_elbow |
| CoM | 0.003 mm | link2_shoulder |
| Lxx, Lyy, Lzz | 0.0008 % of the largest moment | link3_elbow |
| Products | 0.0004 % of the largest moment | link2_shoulder |

Moving mass: 25.726 kg (reference 25.73 kg).

## Assembly and interference (guide sections 6 and 7.2)

AssembleRevC built `robot_revC.SLDASM` with the joint mates. The zero pose
and the J2 = +30° direction check passed. All 14 poses PASS:

| Pose | Result |
|---|---|
| Zero, J1 ±170, J4 180, J7 180 | no interference |
| J2 −90, J2 110 | no interference, link2–link1 31.6 mm (ref. 31.6) |
| J3 150 | no interference, link3–actuator_J3 3.5 mm (ref. 3.5) |
| J5 −40 | no interference, actuator_J6–link4 1.7 mm (ref. 1.7) |
| J5 120 | no interference, torch–link4 43.8 mm (ref. 43.8) |
| J6 60 | no interference, link7–link5 5.6 mm (ref. 5.6) |
| J6 −60 | no interference, link7–actuator_J5 2.1 mm (ref. 2.1) |
| J5 120 + J6 −60 | 2 interferences (expected coupled collision) |
| J2 110 + J3 130 | 6 interferences (expected coupled collision) |

## Consequence

`matlab/init_robot_params.m` reads the SolidWorks CSV and sets
`params.dynamics.cad.report_ready = true`. Results become report-ready once
`run_all.m` passes in MATLAB on this state.
