"""Collision checks for reference CAD rev. B (Open CASCADE booleans).

Places every link for a joint vector q [deg] (same kinematics as
init_robot_params.m) and reports pairwise intersection volumes > 1 mm^3.

Run:  python collision_check.py              (zero pose + single-joint sweeps)
      Actuator solids move with the link that carries their housing.
      python collision_check.py q1 ... q7    (one pose, degrees)
"""
import sys, os, math, itertools
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from build_reference_cad import build, LINK_OF
from OCP.gp import gp_Trsf, gp_Ax1, gp_Pnt, gp_Dir, gp_Vec
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
P = build()
from OCP.STEPControl import STEPControl_Reader
_r=STEPControl_Reader(); _r.ReadFile(os.path.join(HERE, '..', 'step', 'base.step')); _r.TransferRoots()
P = {'base': _r.OneShape(), **P}
names = list(P)
_IDX = {'base': 0, 'link1_waist': 1, 'link2_shoulder': 2, 'link3_elbow': 3,
        'link4_twist': 4, 'link5_wrist_in': 5, 'link6_wrist_out': 6,
        'link7_tool': 7}
link_of = {n: _IDX[LINK_OF.get(n, n)] for n in names}
JP = [(0,0,300),(0,0,300),(0,0,650),(0,0,1000),(0,0,1000),(0,0,1000),(0,0,1000)]
AX = [(0,0,1),(0,1,0),(0,1,0),(0,0,1),(0,1,0),(1,0,0),(0,0,1)]
def vol(s):
    g=GProp_GProps(); BRepGProp.VolumeProperties_s(s,g); return g.Mass()
def common(a,b): return vol(BRepAlgoAPI_Common(a,b).Shape())
def pose(q):
    """Transforms (global) per link for joint vector q [deg], zero pose = identity."""
    T=[gp_Trsf()]; cur=gp_Trsf()
    for k in range(7):
        r=gp_Trsf(); r.SetRotation(gp_Ax1(gp_Pnt(*JP[k]),gp_Dir(*AX[k])), math.radians(q[k]))
        cur=cur.Multiplied(r); T.append(cur)
    return T
def placed(q):
    T=pose(q); return {n:BRepBuilderAPI_Transform(P[n],T[link_of[n]],True).Shape() for n in names}
def collisions(q, tol=1.0, skip_same=True):
    S=placed(q); out=[]
    for a,b in itertools.combinations(names,2):
        if link_of[a]==link_of[b]: continue
        v=common(S[a],S[b])
        if v>tol: out.append((a,b,v))
    return out
def mindist(q, a, b):
    S=placed(q); return BRepExtrema_DistShapeShape(S[a],S[b]).Value()
if __name__ == '__main__':
    if len(sys.argv) == 8:  # one pose
        q = [float(a) for a in sys.argv[1:]]
        print(q, collisions(q) or 'no collision')
        sys.exit()
    print('zero pose:', collisions([0]*7) or 'no overlap')
    limits = [(-170, 170), (-90, 110), (-10, 150), (-180, 180),
              (-40, 120), (-60, 60), (-180, 180)]
    if len(sys.argv) == 15:     # optional: 7 lower and 7 upper limits
        v = [int(a) for a in sys.argv[1:]]
        limits = list(zip(v[:7], v[7:]))
    for j, (lo, hi) in enumerate(limits):
        angles = list(range(0, hi + 1, 10)) + list(range(-10, lo - 1, -10))
        bad = [a for a in angles
               if collisions([a if k == j else 0 for k in range(7)])]
        print('J%d %s: %s' % (j + 1, (lo, hi), 'clear' if not bad else bad), flush=True)
