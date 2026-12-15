"""Test-only reference results for the Motus linear frame (LinearFrameReferenceTests).

Independent solver: PyNite (PyNiteFEA). It is not a Motus dependency. Run:

    python -m venv .venv && .venv/bin/pip install PyNiteFEA==3.3.0
    .venv/bin/python tools/structures/pynite_reference.py

The script reads tests/fixtures/structures/reference_cases.json and writes
tests/fixtures/structures/reference_pynite.csv (node displacements and support reactions).
Self-weight is a uniform global load of (mass per metre) * g on each member.
"""
import csv
import json
import math
import pathlib

from Pynite import FEModel3D

ROOT = pathlib.Path(__file__).resolve().parents[2]
FIX = ROOT / "tests" / "fixtures" / "structures"


def main():
    spec = json.loads((FIX / "reference_cases.json").read_text())
    s = spec["section"]
    ro, ri = s["outerRadiusM"], max(0.0, s["outerRadiusM"] - s["wallM"])
    area = math.pi * (ro ** 2 - ri ** 2)
    inertia = math.pi / 4 * (ro ** 4 - ri ** 4)
    mpm = s["densityKgM3"] * area
    g = spec["gravity"]
    rows = []
    for case in spec["cases"]:
        m = FEModel3D()
        m.add_material("mat", s["youngPa"], s["shearPa"], 0.3, s["densityKgM3"])
        m.add_section("sec", area, inertia, inertia, 2 * inertia)
        for name, x, y, z in case["nodes"]:
            m.add_node(name, x, y, z)
        for name, a, b in case["members"]:
            m.add_member(name, a, b, "mat", "sec")
            for axis, gv in zip(("FX", "FY", "FZ"), g):
                if gv != 0:
                    m.add_member_dist_load(name, axis, mpm * gv, mpm * gv)
        for name in case["supports"]:
            m.def_support(name, True, True, True, True, True, True)
        for mem, t, *w in case["wrenches"]:
            length = m.members[mem].L()
            for axis, v in zip(("FX", "FY", "FZ", "MX", "MY", "MZ"), w):
                if v != 0:
                    m.add_member_pt_load(mem, axis, v, t * length)
        m.analyze_linear(check_statics=True)
        combo = "Combo 1"
        for name in case["outputs"]:
            n = m.nodes[name]
            rows.append([case["id"], name, "disp"] + [f"{v[combo]:.12e}" for v in (n.DX, n.DY, n.DZ, n.RX, n.RY, n.RZ)])
        for name in case["supports"]:
            n = m.nodes[name]
            rows.append([case["id"], name, "reaction"] + [f"{v[combo]:.12e}" for v in (n.RxnFX, n.RxnFY, n.RxnFZ, n.RxnMX, n.RxnMY, n.RxnMZ)])
    with open(FIX / "reference_pynite.csv", "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["case", "node", "kind", "x", "y", "z", "rx", "ry", "rz"])
        w.writerows(rows)


if __name__ == "__main__":
    main()
