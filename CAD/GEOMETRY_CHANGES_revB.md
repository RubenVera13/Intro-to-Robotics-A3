# Reference CAD revision B: geometry changes

Revision A (`CAD/step/Robot_7DOF_ZeroPose.step`, 2026-11-29) had solids that
overlapped at every joint and a wrist that could not move (see
`VALIDATION_2026-11-29.md`). Revision B rebuilds each link from the same
kinds of features with new dimensions, so that:

- no two links overlap;
- every joint reaches its range on its own without collision;
- the welding path is collision-free.

**Unchanged:** every joint point, axis and `CS_LINK` frame, and the TCP.
The kinematics in `init_robot_params.m` are unchanged, apart from the J6
limit (see the end of this file).

- Source: `CAD/reference_model/build_reference_cad.py`. It is parametric
  and each feature carries a comment.
- STEP output: `CAD/step/revB/`, one file per link plus the assembly, in
  mm, in the global zero pose.
- Mass properties: `CAD/reference_model/mass_properties_from_step.py`,
  which writes `CAD/mass_properties.csv`.

All dimensions below are in mm, in the base frame, in the zero pose (arm
vertical). Joint points: J1/J2 at z = 300, J3 at z = 650, wrist center W
(J4 to J7) at z = 1000, TCP at z = 1150. "Cylinder r, axis, from → to"
means a solid cylinder; "tube ro/ri" means a hollow one.

## Design rules (why revision B cannot collide)

1. **Shoulder and elbow: disjoint Y slabs.** J2 and J3 both rotate about
   Y, so parts that sit in different Y ranges cannot meet near those
   joints, whatever the angle.

   | Y range (near shoulder/elbow) | Occupied by |
   |---|---|
   | y = −2 … 80 | link1 pedestal and J2 boss |
   | y = −127 … −5 | link2 (upper arm, offset tube on the y = −85 axis) |
   | y = −40 … 40 | link3 (forearm on the J4 axis) |

   Neighbouring links leave 3 mm axial gaps (y = −5/−2 and y = −43/−40).

2. **Wrist: gimbal.** J5, J6 and J7 rotate about axes through W, which
   keeps every point at a fixed distance from W.

   | Distance from W | Occupied by |
   |---|---|
   | ≤ 45 mm | link6 (J7 housing) |
   | 45 … 61 mm | link5 (equatorial ring) |
   | ≥ 74 mm | link4 (J5 fork) |

   The pivot stubs cross the gaps only along their own rotation axis, so
   these three links can never touch. Only the slender link7 shaft and the
   torch reach outward.

## Changes per part

| Part | Revision A | Revision B | Reason |
|---|---|---|---|
| **base** | – | Unchanged (uses `CAD/step/base.step`) | – |
| **link1_waist** | Turntable r 88; column r 68; two Y bosses r 50 on both sides of the shoulder (y ≈ −84 and +66) | **Turntable:** cylinder r 88, Z, z 62 → 80. **Column:** tube 60/50, Z, z 80 → 210. **Pedestal:** box x ±40, y −2 → 80, z 80 → 300, with a pocket of x ±30, y 8 → 70, z 80 → 250. **J2 boss:** cylinder r 50, Y, through (0, ·, 300), y −2 → 80 | The column top at z = 210 stays below the upper arm's sweep, which comes down to z ≈ 228 at J2 = 110°. All shoulder hardware moves to the +Y side, so the upper arm never passes through it. |
| **link2_shoulder** | Tube r 42/32 on the y = −72 axis (spans y −114 … −30); bosses r 48; separate hub r 34 at y −34 … 0 that overlapped link1 | **Shoulder boss:** tube 48/30, Y, at z 300, y −127 → −5. **Arm:** tube 42/32, Z, axis (0, −85), z 300 → 650 (spans y −127 … −43). **Elbow boss:** tube 48/30, Y, at z 650, y −127 → −43. The separate hub is removed. | Moving the axis from y = −72 to y = −85 leaves a 3 mm gap to the forearm slab (rev. A overlapped it by 8 mm, which stopped the elbow at 138°). The hub overlapped link1 by 0.33 kg. |
| **link3_elbow** | Hub r 46 on Y; tube r 38/28 up to z ≈ 982; collar r 42/48 up to z 1024, enclosing the wrist | **Elbow hub:** tube 46/25, Y, at z 650, y −40 → 40. **Forearm:** tube 38/28, Z, z 650 → 880. **J4 flange:** cylinder r 48, Z, z 880 → 900 | The forearm now ends 100 mm below W instead of 24 mm above it. This was the main reason the wrist was blocked. The twist bearing sits at z = 900; the J4 frame stays at W (sliding a frame along its own axis does not change the kinematics). |
| **link4_twist** | Housing r 58 at z 930 … 982; Y bosses r 24 at y ≈ ±62 | **Ring:** cylinder r 50, Z, z 902 → 925. **Bridge:** box x ±20, y ±88, z 902 → 925. **Fork plates:** box x ±20, \|y\| 74 → 88, z 925 → 990, then x ±16, z 990 → 1000. **J5 bosses:** cylinder r 16, Y, at W, \|y\| 74 → 88 | The fork is now at least 74 mm from W, outside link5's sphere. It is narrow in x (±20) so that link7 clears it at J5 = ±120° combined with J6 = ±60°. |
| **link5_wrist_in** | Block/yoke with X bosses r 24 at \|x\| ≈ 44 … 68 and Y bosses r 30 | **Ring:** tube 60/45, Z, z 992 → 1008 (an equatorial ring around W). **J5 pivot stubs:** cylinder r 10, Y, at W, \|y\| 59 → 72 | Outer gimbal ring. It stays within 61 mm of W, apart from the stubs on the J5 axis. |
| **link6_wrist_out** | Yoke with X bosses r 22 at \|x\| ≈ 56, Z boss r 30/38 | **J7 housing:** tube 30/15, Z, z 975 → 1025. **J6 pivot stubs:** cylinder r 10, X, at W, \|x\| 29 → 43 | Inner gimbal body. It stays within 45 mm of W. |
| **link7_tool** | Flange r 48 at z 1000; shaft r 26/16; end r 44 at z 1140, overlapping the torch | **Shaft:** cylinder r 10, Z, z 978 → 1095, through the J7 housing bore (r 15). **Tool flange:** cylinder r 30, Z, z 1095 → 1105 | Slim enough to pass the gimbal rings. The flange sits beyond link4's reach. |
| **torch** | r 9 … 28, starting at z 961 (inside the wrist) | **Body:** cylinder r 16, Z, z 1105 → 1128. **Cone:** r 16 → 8, z 1128 → 1145. **Nozzle:** cylinder r 5, z 1145 → 1150 (tip = TCP) | Starts on the tool flange instead of inside link7. It stays straight along +Z. Its mass is still a placeholder 1.0 kg. |

All structural parts are 6061-T6 (2700 kg/m³).

### Reproducing it in SolidWorks

For each part, create `CS_LINK` at the joint point and sketch every feature
above relative to the global zero-pose coordinates minus the joint point.
For example, link2's arm tube runs from z = 0 to 350 in `CS_LINK`, with
its axis at y = −85. Build the gaps exactly as listed: 3 mm axial gaps at
the shoulder and elbow, and 2 mm at the pivot stubs. Those gaps are what
make the assembly collision-free. Then run the collision checks from
section 6 of `SOLIDWORKS_GUIDE.md` and compare with the table below.

## Verification (Open CASCADE boolean intersections)

| Check | Result |
|---|---|
| Overlap between any two links, zero pose | none (pairwise intersection volume < 1 mm³) |
| J1 ±170, J2 −90…110, J3 −10…150, J4 ±180, J5 ±120, J6 ±60, J7 ±180, one joint at a time in 10° steps | no collision |
| Clearance at the limits | shoulder 3.0 mm (J2 = −90 and 110°); elbow 3.0 mm (J3 = 150°); torch to link4 34 mm (J5 = ±120°); link7 to link5 5.6 mm (J6 = 60°) |
| Welding path (116 poses from the IK, every 20th sample) | no collision |
| Combined extremes, grid J2 {−90, 0, 110} × J3 {−10, 130} × J5 {±120, 0} × J6 {±60, 0} (54 poses) | 45 clear; the 9 collisions are all J2 = 110° with J3 = 130° (see below) |

### Coupled limits

These are poses that are collision-free one joint at a time but not in
combination. The path does not use them.

- **J6:** link7 touches link5's ring at about 66° (one joint alone). The J6
  limit is therefore **±60°**. The MATLAB path uses −9 … 17°.
- **Elbow folded with the shoulder lowered:** J2 = 110° together with
  J3 ≥ 130° folds the wrist into the turntable and base. Any arm with these
  link lengths does that. With J2 at 0° or −90°, J3 = 130° is clear for every
  wrist angle in the grid.
- **Elbow folded with the wrist pointing down:** J3 = 150° with J5 ≥ 90°
  lets the torch nozzle touch the pedestal (14 mm³).

These need software limits in a real controller. For this project it is
enough to state them in the report.

## Effect on mass and torque

The torques come from the Octave copy of the pipeline. They use
placeholder motors and torch, so they are **not report results**.

| | Rev. A (uploaded) | Rev. B |
|---|---|---|
| Moving mass | 30.12 kg (about 4.5 kg of it in overlaps) | 23.26 kg (structure 13.96, motors 8.30, torch 1.00) |
| Shoulder peak / RMS | 65.6 / 47.2 N·m | 43.7 / 31.2 N·m |
| Elbow peak / RMS | 30.0 / 26.1 N·m | 18.9 / 16.4 N·m |
| Waist peak | 4.2 N·m | 2.6 N·m |
| Wrist joints peak | < 0.5 N·m | < 0.5 N·m |
| Static, arm horizontal: shoulder / elbow | 90.1 / 34.2 N·m | 60.9 / 21.7 N·m |

The shoulder and elbow are back within the actuator targets (≥ 70 and
≥ 35 N·m).
