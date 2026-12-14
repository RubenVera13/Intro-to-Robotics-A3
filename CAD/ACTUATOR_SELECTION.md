# Actuator, gearbox and torch selection

> **Update (revision C, 2026-11-29):** J3 is now FHA-25C-50-US250 with brake
> (4.8 kg, 150 / 35 N·m, 90 rpm, 1.0 kg·m²), and the tool package on link7
> is 2.25 kg (GX-R 400G neck, X-R Sensor T1 and flange). The actuators are
> modelled bodies in the CAD. See `GEOMETRY_CHANGES_revC.md` for the current
> values and torques. The tables below are the original selection.

Status (2026-11-29): **proposed selection, masses entered in
`CAD/mass_properties.csv`.** The torques below come from a Python replica of
the MATLAB pipeline (path, sequential IK, Savitzky-Golay smoothing, recursive
Newton-Euler). With the previous placeholder masses the replica reproduces the
verified MATLAB R2026b peaks (waist 2.62, shoulder 43.73, elbow 18.85 N·m) and
peak speeds (49.5 / 38.6 / 56.2 deg/s). They become report results once
`run_simulation.m` has been re-run in MATLAB and its `actuator_sizing` table
and the Simscape comparison agree with them.

The structure is still the conceptual reference CAD (rev. B, 6061-T6), so
"report-ready" means: real actuator and torch masses on a conceptual
structure. State this in the report.

## 1. Requirements and selection rules

Requirements from the welding path (rev. B kinematics, nominal timing):

| Joint | Peak speed [deg/s] | Peak accel. [deg/s²] |
|---|---|---|
| J1 waist | 49.5 | 148 |
| J2 shoulder | 38.6 | 106 |
| J3 elbow | 56.2 | 166 |
| J4 twist | 12.9 (MATLAB) | 65 |
| J5 wrist in | 22.2 | 86 |
| J6 wrist out | 20.1 | 70 |
| J7 tool | 37.5 | 78 |

Rules applied (see also `SOLIDWORKS_GUIDE.md`, section 4):

1. Output-side datasheet values. Maximum (repeated peak) torque ≥ 1.5 × the
   larger of (a) the path peak at **twice** the nominal path speed and (b) the
   worst static gravity torque anywhere inside the joint limits. Continuous
   torque ≥ 1.5 × the RMS torque on the nominal path. Maximum output speed
   ≥ 1.5 × the peak speed at twice the path speed.
2. Actuator torque = link torque (inverse dynamics) + rotor inertia reflected
   to the output × q̈. The rigidBodyTree and Simscape model do not contain the
   rotors, so `check_actuator_sizing.m` adds this term. For the shoulder it is
   7.6 N·m at the nominal path, which is not negligible.
3. The housing of actuator k is bolted to link k−1, so its mass sits on link
   k−1 (CSV rows `actuator_Jk`). The J1 actuator is on the fixed base and is
   not part of the moving mass.
4. Gravity-loaded joints (J2, J3) take the holding-brake variant.
5. One product family (Harmonic Drive FHA-C hollow-shaft servo actuators:
   AC servo motor + strain-wave gear + cross-roller output bearing + encoder)
   for every joint. The hollow shaft carries the torch cable hose and the
   wiring through the arm.

## 2. Selection per joint

| Joint | Actuator (motor + gear) | Ratio | Mass [kg] | Mounted on (CSV row) | CoM in that link's CS_LINK [m] | Max torque [N·m] | Cont. torque [N·m] | Max speed [rpm] | Rotor inertia at output [kg·m²] |
|---|---|---|---|---|---|---|---|---|---|
| J1 waist | FHA-17C-50-US250 | 50 | 2.5 | base (fixed, not in CSV) | – | 39 | 15 | 96 | 0.17 |
| J2 shoulder | FHA-25C-100-US250, with brake | 100 | 4.8 | link1_waist | (0, 0.045, 0) | 230 | 75 | 45 | 4.1 |
| J3 elbow | FHA-17C-100-US250, with brake | 100 | 2.9 | link2_shoulder | (0, −0.085, 0.35) | 57 | 24 | 48 | 0.96 |
| J4 twist | FHA-11C-100 | 100 | 0.62 | link3_elbow | (0, 0, 0.215) | 11 | 4.2 | 60 | 0.067 |
| J5 wrist in | FHA-11C-100 | 100 | 0.62 | link4_twist | (0, 0, 0) = W | 11 | 4.2 | 60 | 0.067 |
| J6 wrist out | FHA-11C-100 | 100 | 0.62 | link5_wrist_in | (0, 0, 0) = W | 11 | 4.2 | 60 | 0.067 |
| J7 tool | FHA-8C-100 | 100 | 0.40 | link6_wrist_out | (0, 0, 0) = W | 4.8 | 2.0 | 60 | 0.029 |

Moving actuator mass: 9.96 kg (J2 to J7). J2 and J3 are modelled as solid
cylinders of the datasheet envelope (Ø155 × 110 mm and Ø128 × 93.5 mm,
axis Y); J4 to J7 as point masses, since their envelopes were not taken from
the drawings.

Why these sizes:

- **J2:** the worst static torque (59.6 N·m, arm straight and horizontal)
  rules out FHA-17C (64 N·m max at 1:160, 24 N·m continuous). FHA-25C-50
  (151 N·m max, 35 N·m continuous) fails the RMS rule (1.5 × 29.8 = 44.6
  N·m). FHA-25C-100 passes both. Its own mass does not load J2 (it sits on
  the J2 axis), so the 4.8 kg only adds waist inertia.
- **J3:** FHA-17C-100 passes with a 1.75 continuous margin. FHA-14C (28 N·m
  max, 6.8 N·m continuous) is too small.
- **J4 to J6:** the loads are below 2 N·m. FHA-8C would meet the nominal case,
  but with a 1.5 kg torch the static wrist torque reaches 1.9 N·m, at its
  2.0 N·m continuous rating. FHA-11C keeps a margin above 2 for that case
  and adds only 0.22 kg per joint.
- **J7:** roll about the torch axis, practically unloaded: the smallest size,
  FHA-8C-100.
- **J1:** load torque is small (10.6 N·m peak at twice the speed); the size
  is set by the output bearing, which must carry the overturning moment of
  the whole arm (about 60 N·m static), and by commonality with J3. FHA-17C-50
  gives the higher output speed (96 rpm).

## 3. Welding torch

Selected (revision C): **tool package of 2.25 kg: neck 0.803 kg (Kemppi,
verbatim) + X-R Sensor T1 1.306 kg + X-R Flange about 0.14 kg; hose
excluded.** The original selection was an air-cooled robotic MIG/MAG torch of
the 400 A class, 0.80 kg (neck + body). Datasheet references for that mass
class:

- Kemppi GX-R Torch 400G 340 mm 0°: 400 A at 100 % (Ar + 18 % CO₂), listed
  weight 803 g (Kemppi GX-R product page; value read from an extracted
  summary of the page, verify it on the page before quoting it).
- D/F Machine Specialties MAC/MAT air-cooled robotic torch, short barrel:
  400 A CO₂ / 260 A argon, approximate weight 1.7 lb = 0.77 kg.

The torch row keeps the geometry of `torch.step` (straight, TCP 0.15 m beyond
J7) and scales the mass to the tool-package value (`TOOL_KG` in
`mass_properties_from_step.py`, now 2.25 kg). Two simplifications must go into the
report's limitations:

- Tool length (decision, 2026-11-29: keep the model's 0.15 m offset). The
  real tool package is longer: the GX-R 400G 340mm 0D neck is 368 mm, and the
  X-R Sensor T1 and flange add about 80 to 100 mm, so the TCP sits about
  0.45 m beyond the tool flange instead of 0.15 m. The mass (2.25 kg) is
  modelled; the kinematics, IK, reach and wrist torques use the short offset.
  With the real length the wrist static torques would be roughly three times
  larger (lever 0.45 m against about 0.12 m to the CoM), so state this as a
  limitation in the report.
  Torque-analysis bound (`torque_analysis.m`, case `long_tool_2p25kg`: 2.25 kg as a
  uniform 0.45 m rod, CoM 0.33 m beyond J7; confirmed in MATLAB R2026b on
  2026-12-03): the J4–J6 static worst case reaches about 7.4 N·m against the
  FHA-11C maximum of 11 N·m, a margin of 1.49, just under the 1.5 rule. All
  other joints pass. **Decision (Rubén, 2026-12-03): keep FHA-11C at J4–J6
  and state this in the report**: a tool of the real length would require
  J4–J6 to be checked again (FHA-14C-100 is the next size up). The uniform
  rod is pessimistic, because the sensor and flange sit next to J7.
- The cable hose package and a collision sensor / torch holder are not
  modelled. The 1.5 kg sensitivity case below covers about 0.7 kg of such
  extra mass at the torch.

## 4. Expected torques with the selected masses

Moving mass 24.72 kg (structure 13.96, actuators 9.96, torch 0.80).
"Actuator" columns include the reflected rotor inertia; "link" columns are
what `inverseDynamics` and Simscape compute.

| Joint | Link peak [N·m] | Link RMS [N·m] | Rotor term peak [N·m] | Actuator peak, nominal [N·m] | Actuator peak, path ×2 [N·m] | Actuator RMS [N·m] | Static worst in limits [N·m] | Margin, max torque | Margin, continuous |
|---|---|---|---|---|---|---|---|---|---|
| J1 waist | 2.23 | 0.60 | 0.44 | 2.64 | 10.58 | 0.70 | 0 | 3.7 | 21 |
| J2 shoulder | 42.05 | 29.43 | 7.59 | 48.11 | 77.30 | 29.76 | 59.58 | 3.0 | 2.5 |
| J3 elbow | 15.74 | 13.68 | 2.79 | 17.05 | 25.20 | 13.70 | 18.11 | 2.3 | 1.8 |
| J4 twist | 0.19 | 0.08 | 0.08 | 0.26 | 0.73 | 0.09 | 1.07 | 10 | 47 |
| J5 wrist in | 0.32 | 0.25 | 0.10 | 0.33 | 0.59 | 0.26 | 1.07 | 10 | 16 |
| J6 wrist out | 0.20 | 0.09 | 0.08 | 0.15 | 0.23 | 0.08 | 1.07 | 10 | 52 |
| J7 tool | 0.00 | 0.00 | 0.04 | 0.04 | 0.16 | 0.01 | 0 | 30 | > 100 |

Margin = datasheet value / requirement (max torque against the larger of the
×2 peak and the static worst case; continuous against the RMS). All joints
meet the 1.5 rule. The peak speeds at twice the path speed are at most
19 rpm, against 45 to 96 rpm.

The shoulder and elbow torques are gravity-dominated: on the nominal path the
gravity part reaches 40.5 and 15.8 N·m, the inertial part only 2.2 and
0.7 N·m (plus the rotor term). At twice the speed the rotor term (×4)
dominates the dynamic part on J2.

### Sensitivity

| Case | J2 actuator peak / RMS / static | J3 actuator peak / RMS / static | J5 static |
|---|---|---|---|
| Nominal (torch 0.80 kg) | 48.1 / 29.8 / 59.6 | 17.1 / 13.7 / 18.1 | 1.07 |
| Path ×0.5 speed | 41.5 / 29.4 | 15.8 / 13.7 | – |
| Path ×2 speed | 77.3 / 33.0 | 25.2 / 14.2 | – |
| Torch 1.5 kg | 51.8 / 32.7 / 65.2 | 19.4 / 15.8 / 21.4 | 1.91 |

With the 1.5 kg torch the elbow's continuous margin falls to 1.52, the
tightest value in the selection.

### Change against the placeholder masses (link torques, nominal)

| | Placeholder (rev. B) | Selected actuators |
|---|---|---|
| Moving mass | 23.26 kg | 24.72 kg |
| Shoulder peak / RMS / static horizontal | 43.73 / 31.2 / 60.92 | 42.05 / 29.4 / 59.58 |
| Elbow peak / RMS / static horizontal | 18.85 / 16.4 / 21.71 | 15.74 / 13.7 / 18.11 |

The moving mass grows, but the distal mass falls: the placeholder put 2.8 kg
of motors and a 1.0 kg torch at the wrist; the selection puts 1.64 kg of
actuators and a 0.80 kg torch there and moves the elbow actuator onto link 2
at the elbow axis.

## 5. Open points

1. **Packaging in CAD (Member 1).** The rev. B parts were drawn around point
   masses. The J2 boss (r 50) is smaller than the FHA-25C (Ø155 × 110), the
   elbow boss (r 48) smaller than the FHA-17C (Ø128 × 93.5), and the gimbal
   wrist (link 6 within 45 mm of W) has no room for FHA-11C/8C bodies. Add the
   actuator envelopes as parts, re-check collisions, and move the CSV CoMs to
   the modelled positions. Moving a wrist actuator by a few centimetres
   changes the shoulder and elbow torques by well under 1 N·m.
2. **Verify in MATLAB.** Pull, run `run('matlab/run_simulation.m')`, and check
   that the Simscape model is rebuilt (it now also rebuilds when
   `CAD/mass_properties.csv` changes), that the Simscape and MATLAB torques
   still agree, and that `results/actuator_sizing.csv` matches section 4.
3. **Not modelled:** gear friction and efficiency (strain-wave gears reach
   about 70 to 80 % at rated load, so the motor-side torque is higher than
   output torque ÷ ratio), drive electronics (servo drives in the cabinet,
   not on the arm), cable hose forces, and the welding process itself.
4. The FHA-C mini masses (8C 0.40, 11C 0.62 kg) are given per frame size in
   the manual and do not include cables.

## Sources

- Harmonic Drive AG, *AC Servo Actuators FHA-C, Engineering Data*
  1018853 11/2019 V03, pp. 12-34:
  <https://harmonicdrive.de/fileadmin/Downloads/Produkte/Projektierungsanleitungen/ED_FHA_C_E_1018853_11_2019_V03.pdf>
- Harmonic Drive LLC, *FHA-C Ratios* (US250 variant, rev. 2019-07-17),
  p. 3 (specifications, continuous torque, mass), p. 5 (outline):
  <https://www.harmonicdrive.net/_hd/content/documents1/FHA-C_Ratios.pdf>
- Harmonic Drive LLC, *FHA-C mini Series AC Servo Actuator Manual*,
  p. 4 (max torque, speed, inertia, mass), p. 25 (continuous torque):
  <https://www.harmonicdrive.net/_hd/content/catalogs/pdf/fha-c_mini_manual.pdf>
- Kemppi GX-R system (robot torches): <https://www.kemppi.com/en/family/gx-r-system>
- D/F Machine Specialties, air-cooled MAC/MAT robotic torches:
  <https://www.dfmachinespecialties.com/mig-torches/remote-mount-mig-torches/air-cooled-mac-400-torches>
- Binzel ROBO catalogue 4.4 (ABIROB A 360/A 500 ratings and CAT3 interface;
  it gives no masses): <https://binzel.mdfkl.by/assets/files/pdf/1/pro_r143_en_robo_web.pdf>
