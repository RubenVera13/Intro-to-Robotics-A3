"""Parametric reference CAD of the 7-DOF welding robot (revision C).

Revision C (2026-11-29) packages the selected Harmonic Drive FHA-C
actuators as separate solids in the revision B links. Revision B text:

Rebuilds the conceptual solids of CAD/step/Robot_7DOF_ZeroPose.step (rev. A,
2026-11-29) with the same joint frames and the same kinds of features, but
with dimensions chosen so that no two links overlap and every joint can
reach its range without collision. Units: mm, global zero pose (arm
vertical, Z up), base origin at [0 0 0]. Joint points (unchanged):
J1/J2 at z = 300, J3 at z = 650, wrist center W (J4..J7) at z = 1000,
TCP at z = 1150.

Run:  python build_reference_cad.py <out_dir>
Needs the OCP package (pip install cadquery-ocp). Writes one STEP per link
plus Robot_7DOF_ZeroPose_revC.step (all solids, one per link). The base
is unchanged from rev. A and is read from CAD/step/base.step when present.

Design rules that make the model collision-free by construction:
  * Shoulder and elbow: link1, link2 and link3 occupy disjoint slabs along
    Y (the shoulder and elbow axes), so rotation about Y cannot make them
    meet near the joints.
  * Wrist: gimbal layout. Every rotation of J5, J6 or J7 is about an axis
    through W and therefore preserves the distance from W. link6 lies
    within 45 mm of W, link5 in the shell 45..61 mm (pivot stubs aside),
    link4 beyond 74 mm, so those three cannot collide for any angle.
    Only link7 and the torch extend outward, and they are slender.
"""
import sys, os
from OCP.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Vec, gp_Trsf
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCone
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.Interface import Interface_Static
from OCP.STEPControl import STEPControl_Reader
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain

W = 1000.0          # wrist center height
X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)

def cyl(r, axis, start, length):
    """Solid cylinder of radius r along unit axis, from point start."""
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*start), gp_Dir(*axis)), r, length).Shape()

def tube(ro, ri, axis, start, length):
    return BRepAlgoAPI_Cut(cyl(ro, axis, start, length), cyl(ri, axis, start, length)).Shape()

def box(x0, x1, y0, y1, z0, z1):
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()

def cone(r1, r2, start, length):
    return BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(*start), gp_Dir(*Z)), r1, r2, length).Shape()

def fuse(*shapes):
    s = shapes[0]
    for t in shapes[1:]:
        s = BRepAlgoAPI_Fuse(s, t).Shape()
    return s

def cut(a, b):
    return BRepAlgoAPI_Cut(a, b).Shape()

# Actuator envelopes (Harmonic Drive FHA-C, CAD/ACTUATOR_SELECTION.md), mm.
# FHA-25C / FHA-17C: phi A x B (with brake) from the FHA-C Ratios datasheet,
# p. 5. FHA-11C / FHA-8C: ESTIMATED envelopes (outline drawing on p. 4 of the
# FHA-C mini manual could not be read); verify before the report.
ACT = {
    'J2': dict(d=155.0, l=110.0),    # FHA-25C-100 with brake
    'J3': dict(d=155.0, l=110.0),    # FHA-25C-50 with brake (was FHA-17C-100)
    'J4': dict(d=60.0, l=65.0),      # FHA-11C-100 (estimate)
    'J5': dict(d=60.0, l=65.0),      # FHA-11C-100 (estimate)
    'J6': dict(d=60.0, l=65.0),      # FHA-11C-100 (estimate)
    'J7': dict(d=50.0, l=60.0),      # FHA-8C-100 (estimate)
}

def actuators():
    """Actuator bodies (housing of actuator k is bolted to link k-1)."""
    r = {k: v['d'] / 2 for k, v in ACT.items()}
    L = {k: v['l'] for k, v in ACT.items()}
    return {
        # J2 on link1, axis Y, output face at y = 0 towards link2.
        'actuator_J2': ('link1_waist', cyl(r['J2'], Y, (0, 0, 300), L['J2'])),
        # J3 on link2 at the elbow, axis Y, output face at y = -43.5
        # towards the forearm hub (y = -40).
        'actuator_J3': ('link2_shoulder',
                        cyl(r['J3'], Y, (0, -43.5 - L['J3'], 650), L['J3'])),
        # J4 inside the top of the forearm, axis Z, output face at z = 900.
        'actuator_J4': ('link3_elbow', cyl(r['J4'], Z, (0, 0, 900 - L['J4']), L['J4'])),
        # J5 on a bracket outside the +Y fork plate of link4, axis Y,
        # y = 108 .. 173 (clear of the tool flange at J6 = -60 deg).
        'actuator_J5': ('link4_twist', cyl(r['J5'], Y, (0, 108, W), L['J5'])),
        # J6 on the -X side of link5's ring, axis X.
        'actuator_J6': ('link5_wrist_in',
                        cyl(r['J6'], X, (-61 - L['J6'], 0, W), L['J6'])),
        # J7 inside link6, coaxial with Z, centred on W; output face at the
        # top (z = W + 30) drives link7.
        'actuator_J7': ('link6_wrist_out',
                        cyl(r['J7'], Z, (0, 0, W - L['J7'] / 2), L['J7'])),
    }

def build():
    parts = {}
    # base (fixed): unchanged from rev. A; use CAD/step/base.step.
    # link1_waist: turntable, hollow column, pedestal under the J2 actuator
    # and a clamp ring around it (+Y side, y = 5 .. 40).
    parts['link1_waist'] = fuse(
        cyl(88, Z, (0, 0, 62), 18),                       # z 62..80
        tube(60, 50, Z, (0, 0, 80), 130),                 # z 80..210
        cut(box(-50, 50, 5, 105, 80, 222),                # pedestal, pocketed
            box(-40, 40, 15, 95, 80, 200)),
        tube(88, 78, Y, (0, 5, 300), 35))                 # clamp ring y 5..40
    # link2_shoulder: offset upper arm in the slab y = -154 .. -5, with a
    # cup around the J3 actuator at the elbow.
    parts['link2_shoulder'] = fuse(
        tube(48, 30, Y, (0, -127, 300), 122),             # shoulder boss y -127..-5
        tube(42, 32, Z, (0, -85, 300), 350),              # tube, axis at y = -85
        tube(86, 78, Y, (0, -127, 650), 37))              # J3 cup y -127..-90
    # link3_elbow: forearm on the J4 axis (slab y = -40 .. 40) with the J4
    # actuator housed in its top.
    parts['link3_elbow'] = fuse(
        tube(46, 25, Y, (0, -40, 650), 80),               # elbow hub y -40..40
        tube(38, 28, Z, (0, 0, 650), 185),                # tube z 650..835
        tube(38, 30, Z, (0, 0, 835), 65),                 # J4 housing z 835..900
        tube(48, 30, Z, (0, 0, 885), 15))                 # J4 flange z 885..900
    # link4_twist: twist ring, bridge, J5 fork outside 74 mm from W.
    parts['link4_twist'] = fuse(
        cyl(40, Z, (0, 0, 902), 23),                      # ring z 902..925
        box(-20, 20, -88, 88, 902, 925),                  # bridge
        box(-20, 20, -88, -74, 925, W - 10),              # fork plates
        box(-20, 20, 74, 88, 925, W - 10),
        box(-16, 16, -88, -74, W - 10, W),
        box(-16, 16, 74, 88, W - 10, W),
        cyl(16, Y, (0, -88, W), 14), cyl(16, Y, (0, 74, W), 14),   # J5 bosses
        box(-20, 20, 88, 108, W - 30, W))                 # J5 actuator bracket
    # link5_wrist_in: equatorial ring (r 45..60, |z - W| <= 8), J5 pivot
    # stubs on Y; the J6 actuator sits outside the ring on -X.
    parts['link5_wrist_in'] = fuse(
        tube(60, 45, Z, (0, 0, W - 8), 16),
        cyl(10, Y, (0, -72, W), 13), cyl(10, Y, (0, 59, W), 13))  # |y| 59..72
    # link6_wrist_out: housing around the J7 actuator, within 45 mm of W,
    # with J6 pivot stubs on X.
    parts['link6_wrist_out'] = fuse(
        tube(32, 25, Z, (0, 0, W - 30), 60),              # z 970..1030
        cyl(10, X, (-43, 0, W), 12), cyl(10, X, (31, 0, W), 12))  # |x| 31..43
    # link7_tool: shaft from the J7 output face, and the tool flange.
    parts['link7_tool'] = fuse(
        cyl(10, Z, (0, 0, W + 32), 63),                   # z 1032..1095
        cyl(30, Z, (0, 0, W + 95), 10))                   # flange z 1095..1105
    # torch (part of link7): straight, tip at the TCP (z = 1150).
    parts['torch'] = fuse(
        cyl(16, Z, (0, 0, W + 105), 23),                  # body z 1105..1128
        cone(16, 8, (0, 0, W + 128), 17),                 # z 1128..1145
        cyl(5, Z, (0, 0, W + 145), 5))                    # nozzle z 1145..1150
    # Actuators: separate solids; structure of the same link must not
    # overlap them (their mass would be counted twice).
    for name, (link, body) in actuators().items():
        parts[link] = cut(parts[link], body)
        parts[name] = body
    return parts

LINK_OF = {'base': 'base', 'torch': 'link7_tool',
           **{n: l for n, (l, _) in actuators().items()}}

def clean(shape):
    """Merge coplanar/co-cylindrical faces left by the booleans.

    Without this, link1_waist (several fused bodies plus an enclosed pocket
    void) is valid in memory but reads back from STEP as an invalid B-rep,
    and SolidWorks 2026 then imported it 3.3 kg too heavy (2026-12-06).
    """
    u = ShapeUpgrade_UnifySameDomain(shape, True, True, True)
    u.Build()
    return u.Shape()

def _write(shape, path):
    Interface_Static.SetCVal_s('write.step.unit', 'MM')
    w = STEPControl_Writer(); w.Transfer(shape, STEPControl_AsIs); w.Write(path)
    r = STEPControl_Reader(); r.ReadFile(path); r.TransferRoots()
    return BRepCheck_Analyzer(r.OneShape()).IsValid()

def write_step(shape, path):
    """Write a STEP file and check the B-rep that other CAD systems read back.

    If the round trip is invalid, merge same-domain faces and write again.
    That is what fixes link1_waist; other parts are written unchanged.
    """
    if _write(shape, path):
        return shape
    shape = clean(shape)
    if not _write(shape, path):
        raise RuntimeError('invalid B-rep after STEP round trip: ' + path)
    print('  cleaned faces of', os.path.basename(path))
    return shape

if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else '.'
    os.makedirs(out, exist_ok=True)
    parts = build()
    here = os.path.dirname(os.path.abspath(__file__))
    base_file = os.path.join(here, '..', 'step', 'base.step')
    if os.path.exists(base_file):
        from OCP.STEPControl import STEPControl_Reader
        r = STEPControl_Reader(); r.ReadFile(base_file); r.TransferRoots()
        parts = {'base': r.OneShape(), **parts}
    from OCP.TopoDS import TopoDS_Compound
    from OCP.BRep import BRep_Builder
    comp = TopoDS_Compound(); b = BRep_Builder(); b.MakeCompound(comp)
    for name, s in parts.items():
        s = write_step(s, os.path.join(out, name + '.step')); b.Add(comp, s)
    Interface_Static.SetCVal_s('write.step.unit', 'MM')
    w = STEPControl_Writer(); w.Transfer(comp, STEPControl_AsIs)
    w.Write(os.path.join(out, 'Robot_7DOF_ZeroPose_revC.step'))
    print('wrote', len(parts), 'parts to', out)
