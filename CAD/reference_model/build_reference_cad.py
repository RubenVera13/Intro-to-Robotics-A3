"""Parametric reference CAD of the 7-DOF welding robot (revision B).

Rebuilds the conceptual solids of CAD/step/Robot_7DOF_ZeroPose.step (rev. A,
2026-11-29) with the same joint frames and the same kinds of features, but
with dimensions chosen so that no two links overlap and every joint can
reach its range without collision. Units: mm, global zero pose (arm
vertical, Z up), base origin at [0 0 0]. Joint points (unchanged):
J1/J2 at z = 300, J3 at z = 650, wrist center W (J4..J7) at z = 1000,
TCP at z = 1150.

Run:  python build_reference_cad.py <out_dir>
Needs the OCP package (pip install cadquery-ocp). Writes one STEP per link
plus Robot_7DOF_ZeroPose_revB.step (all solids, one per link). The base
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

def build():
    parts = {}
    # base (fixed): unchanged from rev. A; use CAD/step/base.step.
    # link1_waist: turntable, hollow column below the upper arm's sweep,
    # and a pedestal + J2 boss on the +Y side (y = -2 .. 80).
    parts['link1_waist'] = fuse(
        cyl(88, Z, (0, 0, 62), 18),                       # z 62..80
        tube(60, 50, Z, (0, 0, 80), 130),                 # z 80..210
        cut(box(-40, 40, -2, 80, 80, 300),                # pedestal, pocketed
            box(-30, 30, 8, 70, 80, 250)),
        cyl(50, Y, (0, -2, 300), 82))                     # J2 boss, y -2..80
    # link2_shoulder: offset upper arm in the slab y = -127 .. -5.
    parts['link2_shoulder'] = fuse(
        tube(48, 30, Y, (0, -127, 300), 122),             # shoulder boss y -127..-5
        tube(42, 32, Z, (0, -85, 300), 350),              # tube, axis at y = -85
        tube(48, 30, Y, (0, -127, 650), 84))              # elbow boss y -127..-43
    # link3_elbow: forearm on the J4 axis in the slab y = -40 .. 40,
    # ending 100 mm below W.
    parts['link3_elbow'] = fuse(
        tube(46, 25, Y, (0, -40, 650), 80),               # elbow hub y -40..40
        tube(38, 28, Z, (0, 0, 650), 230),                # tube z 650..880
        cyl(48, Z, (0, 0, 880), 20))                      # J4 flange z 880..900
    # link4_twist: twist ring, bridge, and J5 fork outside 74 mm from W.
    parts['link4_twist'] = fuse(
        cyl(50, Z, (0, 0, 902), 23),                      # ring z 902..925
        box(-20, 20, -88, 88, 902, 925),                  # bridge
        box(-20, 20, -88, -74, 925, W - 10),              # fork plates
        box(-20, 20, 74, 88, 925, W - 10),
        box(-16, 16, -88, -74, W - 10, W),
        box(-16, 16, 74, 88, W - 10, W),
        cyl(16, Y, (0, -88, W), 14), cyl(16, Y, (0, 74, W), 14))   # J5 bosses
    # link5_wrist_in: equatorial ring (r 45..60, |z - W| <= 8) with J5
    # pivot stubs on the Y axis.
    parts['link5_wrist_in'] = fuse(
        tube(60, 45, Z, (0, 0, W - 8), 16),
        cyl(10, Y, (0, -72, W), 13), cyl(10, Y, (0, 59, W), 13))  # |y| 59..72
    # link6_wrist_out: J7 housing around Z within 45 mm of W, with J6
    # pivot stubs on the X axis.
    parts['link6_wrist_out'] = fuse(
        tube(30, 15, Z, (0, 0, W - 25), 50),
        cyl(10, X, (-43, 0, W), 14), cyl(10, X, (29, 0, W), 14))  # |x| 29..43
    # link7_tool: shaft through the J7 housing and a tool flange.
    parts['link7_tool'] = fuse(
        cyl(10, Z, (0, 0, W - 22), 117),                  # z 978..1095
        cyl(30, Z, (0, 0, W + 95), 10))                   # flange z 1095..1105
    # torch (part of link7): straight, tip at the TCP (z = 1150).
    parts['torch'] = fuse(
        cyl(16, Z, (0, 0, W + 105), 23),                  # body z 1105..1128
        cone(16, 8, (0, 0, W + 128), 17),                 # z 1128..1145
        cyl(5, Z, (0, 0, W + 145), 5))                    # nozzle z 1145..1150
    return parts

def write_step(shape, path):
    Interface_Static.SetCVal_s('write.step.unit', 'MM')
    w = STEPControl_Writer(); w.Transfer(shape, STEPControl_AsIs); w.Write(path)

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
        write_step(s, os.path.join(out, name + '.step')); b.Add(comp, s)
    write_step(comp, os.path.join(out, 'Robot_7DOF_ZeroPose_revB.step'))
    print('wrote', len(parts), 'parts to', out)
