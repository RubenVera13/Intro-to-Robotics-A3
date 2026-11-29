# Reference CAD revision C: actuators packaged in the links

Revision C takes revision B (`GEOMETRY_CHANGES_revB.md`) and builds the
selected Harmonic Drive FHA-C actuators into the links as **separate
solids**. Each actuator body carries its datasheet mass and sits where its
housing is bolted, on link k−1 for actuator k. These bodies replace the
point-mass rows in `CAD/mass_properties.csv`.

**Unchanged:** every joint point, axis, `CS_LINK` frame and the TCP
(z = 1150 mm in the zero pose).

**Files:**
- Source: `CAD/reference_model/build_reference_cad.py`.
- STEP: `CAD/step/revC/`, in mm, in the global zero pose. It contains one
  file per link, one per actuator (`actuator_J2.step` … `actuator_J7.step`)
  and the assembly `Robot_7DOF_ZeroPose_revC.step`.
- CSV: `CAD/reference_model/mass_properties_from_step.py` writes
  `CAD/mass_properties.csv`. The structure rows use 6061-T6 at
  2700 kg/m³. The actuator and tool-package rows use their datasheet or
  package mass, with the density scaled to the modelled envelope.

## Inputs taken from the actuator thread

- **Elbow (J3): FHA-25C-50-US250 with brake, replacing FHA-17C-100.**
  Datasheet values: 4.8 kg, max 150 N·m, continuous 35 N·m, 90 rpm, rotor
  inertia at the output 1.0 kg·m². It replaces FHA-17C-100 because the
  heavier tool package drops the FHA-17C continuous margin to 1.33. The
  values are updated in `params.dynamics.actuator` (J3 column).
- **Tool package on link7: `TOOL_KG = 2.25` kg.** This is a single
  parameter in `mass_properties_from_step.py`. It adds up the Kemppi GX-R
  400G neck (0.803 kg), the X-R Sensor T1 collision sensor (1.306 kg) and
  the X-R flange (about 0.14 kg). The hose package is excluded. Geometry
  and CoM follow `torch.step`, which puts the CoM 122 mm beyond J7. A real
  sensor sits closer to the flange, so this is conservative for the torque.
- **Tool offset kept at 0.15 m (Rubén's decision, 2026-11-29).** The real
  neck is 368 mm long plus the sensor and flange (TCP about 0.45 m beyond the
  flange). The kinematics stay unchanged; this is a report limitation, see
  `ACTUATOR_SELECTION.md` section 3.

## Actuator envelopes

| Actuator | Envelope used [mm] | Source |
|---|---|---|
| J2 FHA-25C-100 (brake) | Ø155 × 110 | FHA-C Ratios datasheet, p. 5: φA = 155, B = 110 with brake |
| J3 FHA-25C-50 (brake) | Ø155 × 110 | same |
| J4, J5, J6 FHA-11C-100 | Ø60 × 65 | **Estimated envelope; datasheet drawing not read** (FHA-C mini manual, p. 4: the outline values are only in the drawing images). Check it before quoting. |
| J7 FHA-8C-100 | Ø50 × 60 | **Estimated envelope; datasheet drawing not read**, same source |

Possible mass discrepancy: the datasheet extract lists FHA-25C with brake
at 4.7 kg, against 4.8 kg in the selection. The two footnotes in that
datasheet disagree, so check this on the PDF.

## Changes per part (mm, base frame, zero pose)

| Part | Revision B | Revision C | Reason |
|---|---|---|---|
| **actuator_J2** (new, on link1) | Point mass | Cylinder Ø155, axis Y, through (0, ·, 300), y 0 → 110. Its output face at y = 0 drives link2 (shoulder boss ends at y = −5). | FHA-25C body |
| **link1_waist** | Pedestal x ±40, y −2 → 80, z 80 → 300; J2 boss r 50, y −2 → 80 | **Pedestal:** box x ±50, y 5 → 105, z 80 → 222 (under the actuator), with a pocket of x ±40, y 15 → 95, z 80 → 200. **Clamp ring:** tube 88/78, axis Y, at z 300, y 5 → 40. Turntable and column are unchanged. | Carries the larger J2 actuator |
| **actuator_J3** (new, on link2) | Point mass | Cylinder Ø155, axis Y, at z 650, y −153.5 → −43.5. Its output face at y = −43.5 drives the forearm hub (y = −40). | FHA-25C-50 body |
| **link2_shoulder** | Elbow boss tube 48/30, y −127 → −43 | **Elbow cup:** tube 86/78, axis Y, at z 650, y −127 → −90. The upper-arm tube is trimmed by the actuator envelope. The shoulder boss and tube are unchanged. | Holds the elbow actuator. The upper-arm slab now runs from y −154 to −5. |
| **actuator_J4** (new, on link3) | Point mass | Cylinder Ø60, axis Z, z 835 → 900. Its output face at z = 900 drives link4 (ring at z 902). | FHA-11C inside the forearm |
| **link3_elbow** | Tube 38/28 to z 880; flange r 48, z 880 → 900 | **Tube:** 38/28, z 650 → 835. **J4 housing:** tube 38/30, z 835 → 900. **Flange:** ring 48/30, z 885 → 900. | Houses the J4 actuator |
| **actuator_J5** (new, on link4) | Point mass at W | Cylinder Ø60, axis Y, at W, y 108 → 173 (outside the +Y fork plate) | No room inside the gimbal. 108 mm keeps the tool flange clear at J6 = −60°. |
| **link4_twist** | Ring r 50 | **Ring:** r 40 (z 902 → 925). **J5 actuator bracket:** box x ±20, y 88 → 108, z 970 → 1000. Fork, bridge and bosses are unchanged. | The smaller ring lets J5 reach −40°. The bracket stays below W so the tool flange passes over it. |
| **actuator_J6** (new, on link5) | Point mass at W | Cylinder Ø60, axis X, at W, x −126 → −61 (outside link5's ring) | No room inside the gimbal. On −X it frees positive J5, the direction the path uses. |
| **link5_wrist_in** | – | Unchanged | – |
| **actuator_J7** (new, on link6) | Point mass at W | Cylinder Ø50, axis Z, z 970 → 1030 (centred on W) | Fits inside the 45 mm sphere of link6 |
| **link6_wrist_out** | Tube 30/15, z 975 → 1025 | **Housing:** tube 32/25, z 970 → 1030. J6 stubs r 10 at \|x\| 31 → 43. | Holds the J7 actuator |
| **link7_tool** | Shaft r 10, z 978 → 1095 (through link6) | **Shaft:** r 10, z 1032 → 1095, starting at the J7 output face. The flange is unchanged. | The J7 body now fills the old bore |
| **torch** | 1.0 kg placeholder, later 0.80 kg | Same geometry, 2.25 kg tool package | See above |

The driving connections between each actuator output and the next link
(shafts through link5's ring and through link4's fork plate) are not
modelled. Their mass is small.

## Joint limits (`init_robot_params.m`)

| Joint | Revision B | Revision C | Why |
|---|---|---|---|
| J5 wrist inboard | ±120 | **−40 … +120** | Beyond about −43°, the J6 actuator (hanging on −X) meets link4's ring. The path uses −1 … 51°. |
| J6 wrist outboard | ±60 | ±60 | Unchanged. At −60°, link7's flange clears the J5 actuator by 2.1 mm. |
| Others | – | Unchanged | – |

## Verification

Open CASCADE boolean intersections, run with
`python CAD/reference_model/collision_check.py`. Actuator bodies move with
the link that carries them.

| Check | Result |
|---|---|
| Overlap between any two solids in the zero pose (links, actuators, base) | none |
| Each joint swept alone to its limits (J1 ±170, J2 −90…110, J3 −10…150, J4 ±180, J5 −40…120, J6 ±60, J7 ±180; 10° steps plus the limits) | no collision |
| Clearance at the limits | shoulder 31.6 mm (J2 = −90/110°), elbow 3.5 mm (J3 = 150°), J6 actuator to link4 1.7 mm (J5 = −40°), link7 to link5 5.6 mm (J6 = 60°), link7 flange to J5 actuator 2.1 mm (J6 = −60°), torch to link4 43.8 mm (J5 = 120°) |
| Welding path (116 IK poses, every 20th sample) | no collision |
| Combined grid J2 {−90, 0, 110} × J3 {−10, 130} × J5 {−40, 0, 120} × J6 {±60, 0} (54 poses) | 40 clear; the 14 collisions are listed below |

Coupled limits. None of them is used by the path.

- **J5 > ~105° with J6 = −60°:** link7 touches the J5 actuator bracket on
  link4 (new in revision C). J5 = 100° with J6 = −60°, and J5 = 120° with
  J6 = −45°, are clear.
- **J2 = 110° with J3 = 130°:** the folded arm reaches the base. This was
  already present in revision B, and any arm with these link lengths does
  it.

## Effect on mass and torque

These come from the Octave replica of the pipeline. They are not report
results until `run_simulation.m` reproduces them in MATLAB. The actuator
columns add the reflected rotor inertia, as `check_actuator_sizing.m`
does.

| | Revision B + datasheet masses (PR #8) | Revision C |
|---|---|---|
| Moving mass | 24.72 kg | 25.73 kg (structure 11.62, actuators 11.86, tool 2.25) |
| Shoulder link peak / RMS | 42.05 / 29.43 N·m | 51.33 / 36.29 N·m |
| Shoulder actuator peak / RMS | 48.11 / 29.76 N·m | 56.84 / 36.60 N·m |
| Elbow link peak / RMS | 15.74 / 13.68 N·m | 20.31 / 17.90 N·m |
| Elbow actuator peak / RMS | 17.05 / 13.70 N·m | 21.78 / 17.92 N·m |
| Static, arm horizontal: shoulder / elbow / J5 | 59.6 / 18.1 / 1.07 N·m | 72.3 / 23.7 / 2.81 N·m |
| Continuous margin J2 / J3 (rated ÷ actuator RMS) | 2.5 / 1.8 | 2.05 / 1.95 |

Two points for the sizing check:

- **J5 and J6 static torque.** With the 2.25 kg tool package, the static
  torque at J5 and J6 reaches 2.8 N·m. That is a 1.49 ratio to the
  FHA-11C continuous rating (4.2 N·m), just under the 1.5 rule if holding
  the tool still is judged against the continuous rating. The rule as
  written compares the static case with the maximum torque (11 N·m, ratio
  3.9), and the path RMS against the continuous rating gives a margin of
  about 6, so the joint passes and FHA-11C is kept. (FHA-14C-100, 1.2 kg,
  28 / 6.8 N·m, would pass the stricter check with margin 2.4.)
- **Shoulder holding torque.** Holding the arm horizontal needs 72.3 N·m,
  close to the FHA-25C-100 continuous rating (75 N·m). The brake carries
  that pose when the arm is parked. The path itself stays at 36.6 N·m
  RMS.
