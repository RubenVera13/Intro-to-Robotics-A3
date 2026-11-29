# Validation of the reference CAD model (2026-11-29)

> Superseded: the geometry problems listed here are fixed in revision B,
> see `GEOMETRY_CHANGES_revB.md`. This file describes revision A.

Inputs: `CAD/step/Robot_7DOF_ZeroPose.step` (10 solids, Open CASCADE
export, mm), the per-link STEP files, `LEEME.txt`,
`PROPIEDADES_MASA_NOTAS.txt`, and the uploaded
`CAD/step/mass_properties_uploaded.csv`. Each solid's mass properties were
recomputed directly from the B-rep (Open CASCADE `BRepGProp`) and compared
with the CSV. The joint ranges were checked by rotating the distal solids
about each joint axis and measuring the new interference volume. The
torques come from an Octave replica of the pipeline (see the end of this
file), because MATLAB was not available.

**Status: CAD-based but not report-ready.** The structure is conceptual
geometry. The motor masses are placeholder point masses and the torch mass
is a placeholder 1.0 kg.

## 1. Frames, units, kinematics: pass

- The assembly is in the zero pose with Z up. The joint points and the TCP
  match `init_robot_params.m`: J1/J2 at z = 300 mm, J3 at 650 mm, J4 to J7
  at 1000 mm, and the TCP at 1150 mm. The torch is straight along +Z.
- The upper arm is offset along Y, as recommended (tube centroid at
  y = −64 mm).
- The CSV is in SI units and in the link frames (origin at each link's
  joint, axes parallel to the base frame).

## 2. Mass, CoM, diagonal inertia: pass

With the stated assumptions (6061-T6 at 2700 kg/m³, the repository's motor
masses as point masses at each link's own joint, and the torch scaled to
1.0 kg), the recomputation reproduces every mass, CoM and Ixx/Iyy/Izz in
the CSV to 5 or 6 significant figures. The moving mass is 30.12 kg, against
13.6 kg for the placeholder model. All seven links are positive-definite
and satisfy the triangle inequality. The CoMs are plausible. For example,
`link1_waist` has its CoM at z = −0.072 m because the turret lies below the
shoulder.

## 3. Products of inertia: fail (corrected)

The products are inconsistent for links 1, 2 and 4. Iyz in kg·m², tensor
convention (−∫yz dm):

| Link | Uploaded CSV | From the STEP geometry |
|---|---|---|
| link1_waist | +0.007552 | −0.005050 |
| link2_shoulder | +0.014672 | +0.013191 |
| link4_twist | −0.000176 | −0.000163 |

For links 1 and 4, the uploaded values equal the solid's own product with
the wrong sign plus the parallel-axis term with the right sign. That is,
two sign conventions were mixed. The other products are about 1e-10 or
smaller (the solids are symmetric).

Open CASCADE's convention was checked on a test solid: its
`MatrixOfInertia` gives tensor elements, so no sign flip is needed. The
corrected file `CAD/mass_properties.csv` is computed from the geometry,
with one row per solid plus placeholder motor rows, and is read with
`csv_products = 'tensor'`.

The effect on this path is small: the waist peak is 4.17 instead of
4.21 N·m and the other joints are unchanged. The fix is still needed for
other motions and for the report.

## 4. Geometry problems to fix in the CAD

1. **Interpenetrating solids.** Adjacent solids overlap at every joint,
   1.65e6 mm³ in total, which is about 4.5 kg of aluminium counted twice
   (for example forearm against the wrist yokes 0.52 + 0.57 kg, upper arm
   against forearm 0.62 kg, wrist yokes against each other 0.58 kg). The
   structural masses, and therefore the torques, are overestimated.
2. **The wrist cannot move.** The forearm solid extends to z = 1024 mm,
   past the wrist center at 1000 mm, and encloses the wrist yokes. Rotating
   J5 or J6 by 20° already creates new interference, but the path needs J5
   at 30 to 51° (the MATLAB run reports −9 to 17° for J6). End the forearm
   about 70 to 80 mm before the wrist center and carry J5 on the twist
   housing's fork.
3. **Elbow.** No new interference up to 136°. It starts at 138° and grows
   from there (about 0.7 cm³ at 150°). The path needs 124° plus a 2°
   margin, so it is feasible, but the 150° limit is not yet.
4. **Shoulder.** It is clear up to 38°, and the upper arm hits the turret
   from about 40° (8 cm³ at ±90°). The path uses 6 to 38°, so it has no
   margin. The starting limits of −90 to 110° need more clearance between
   the turret and the upper arm.
5. **J4 twist:** no new interference at 45°, 90° or 180°.

Until items 2 to 4 are fixed, the joint limits are not CAD-confirmed.
`params.robot.joint_limits_deg` was left unchanged.

## 5. Torques (Octave replica, CAD structure + placeholder motors/torch)

| Joint | Placeholder model peak / RMS [N·m] | CAD reference peak / RMS [N·m] | CAD, static, arm horizontal [N·m] |
|---|---|---|---|
| J1 waist | 2.33 / 0.57 | 4.17 / 1.04 | 0 |
| J2 shoulder | 35.57 / 25.86 | **65.56 / 47.22** | **90.1** |
| J3 elbow | 17.19 / 14.93 | **30.04 / 26.09** | **34.2** |
| J4 twist | 0.13 / 0.05 | 0.27 / 0.11 | |
| J5 wrist in | 0.14 / 0.07 | 0.29 / 0.14 | |
| J6 wrist out | 0.24 / 0.17 | 0.48 / 0.34 | |
| J7 tool | 0 / 0 | 0 / 0 | |

Gravity dominates: the dynamic part is below 2.7 N·m on every joint. The
shoulder now needs 65.6 N·m on the path and 90 N·m to hold the arm
horizontal, which is above the ~70 N·m target. Removing the overlaps
(item 1) lowers these values. The real actuator masses then move them
again.

**Replica.** Path generation is copied from `generate_welding_ik.m`. The
IK is Levenberg-Marquardt with the same weights, initial guess and joint
limits. Smoothing is Savitzky-Golay (degree 2, window 9), followed by
`gradient` and recursive Newton-Euler.

With the placeholder masses the replica reproduces MATLAB's peaks
(2.3 / 35.6 / 17.2 N·m) and the J1 to J3 ranges. Its redundancy resolution
differs for J4 to J7, so treat the wrist torques as indicative.

Before these numbers are used, `run('matlab/run_simulation.m')` in MATLAB
must confirm them and the Simscape agreement.
