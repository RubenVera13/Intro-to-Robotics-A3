"""Check that every per-part STEP file reads back as a valid B-rep.

An invalid B-rep can still give the right volume in Open CASCADE while
another CAD system (SolidWorks) fills holes or voids on import. That is
what made link1_waist.step import 3.3 kg too heavy (2026-12-06).

Run:  python check_step.py [step_dir]      (default: ../step/revC)
Needs the OCP package (pip install cadquery-ocp). Exit code 1 if any file
is invalid.
"""
import os, sys, glob
from OCP.STEPControl import STEPControl_Reader
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

def main(step_dir):
    bad = 0
    for path in sorted(glob.glob(os.path.join(step_dir, '*.step'))):
        r = STEPControl_Reader(); r.ReadFile(path); r.TransferRoots()
        s = r.OneShape()
        p = GProp_GProps(); BRepGProp.VolumeProperties_s(s, p)
        ok = BRepCheck_Analyzer(s).IsValid()
        bad += not ok
        print('%-32s %-8s %10.2f cm3' % (os.path.basename(path),
              'valid' if ok else 'INVALID', p.Mass() / 1e3))
    return bad

if __name__ == '__main__':
    here = os.path.dirname(os.path.abspath(__file__))
    d = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, '..', 'step', 'revC')
    sys.exit(1 if main(d) else 0)
