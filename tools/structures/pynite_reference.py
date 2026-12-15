"""Test-only reference results for the Motus linear frame (LinearFrameReferenceTests).

Independent solver: PyNite (PyNiteFEA). It is not a Motus dependency. Run:

    python -m venv .venv && .venv/bin/pip install PyNiteFEA==3.3.0
    .venv/bin/python tools/structures/pynite_reference.py

The script reads tests/fixtures/structures/reference_cases.json and writes
tests/fixtures/structures/reference_pynite.csv (node displacements and support reactions).

Case features:
- self-weight: a uniform global load of (mass per metre) * g on each structural member;
- wrenches: point forces and moments on members;
- member end releases ("releaseA"/"releaseB": local DOF names "rx ry rz ...");
- supports: fixed node name, or {"node", "fixed": "ux uy ...", "springs": {"uz": k}} (global axes);
- robot: a rigid body that holds members at "grips" [member, t]. PyNite has no rigid link, so the body is a star of
  members 1e6 times stiffer than the structure, from a node at the centre of mass to each grip node; the weight
  acts at the centre-of-mass node;
- stages: lists of members added at each stage. Each stage is a separate linear analysis of the members active
  so far, loaded only by the self-weight of the members added at that stage; displacements and reactions add up.
"""
import csv
import json
import math
import pathlib

from Pynite import FEModel3D

ROOT = pathlib.Path(__file__).resolve().parents[2]
FIX = ROOT / "tests" / "fixtures" / "structures"
DOFS = ["ux", "uy", "uz", "rx", "ry", "rz"]
SPRING = {"ux": "DX", "uy": "DY", "uz": "DZ", "rx": "RX", "ry": "RY", "rz": "RZ"}


def analyse(case, spec, active, weighted, with_loads):
    s = spec["section"]
    ro, ri = s["outerRadiusM"], max(0.0, s["outerRadiusM"] - s["wallM"])
    area = math.pi * (ro ** 2 - ri ** 2)
    inertia = math.pi / 4 * (ro ** 4 - ri ** 4)
    mpm = s["densityKgM3"] * area
    g = spec["gravity"]
    m = FEModel3D()
    m.add_material("mat", s["youngPa"], s["shearPa"], 0.3, s["densityKgM3"])
    m.add_section("sec", area, inertia, inertia, 2 * inertia)
    m.add_material("rigid", s["youngPa"] * 1e6, s["shearPa"] * 1e6, 0.3, 0)
    nodes = {n[0]: n[1:] for n in case["nodes"]}
    members = [mm for mm in case["members"] if mm[0] in active]
    used = {mm[1] for mm in members} | {mm[2] for mm in members}
    for name in used:
        m.add_node(name, *nodes[name])
    robot = case.get("robot") if with_loads else None
    # Split members at robot grip points.
    cuts = {}
    if robot:
        for i, (mem, t) in enumerate(robot["grips"]):
            cuts.setdefault(mem, []).append((t, f"G{i}"))
    for mm in members:
        name, a, b = mm[0], mm[1], mm[2]
        rel = mm[3] if len(mm) > 3 else {}
        pa, pb = nodes[a], nodes[b]
        chain = [(0.0, a)] + sorted(cuts.get(name, [])) + [(1.0, b)]
        for t, gname in chain[1:-1]:
            m.add_node(gname, *[pa[k] + t * (pb[k] - pa[k]) for k in range(3)])
        for k in range(len(chain) - 1):
            sub = name if len(chain) == 2 else f"{name}_{k}"
            m.add_member(sub, chain[k][1], chain[k + 1][1], "mat", "sec")
            # One def_releases call per member: a second call replaces the first.
            ra = rel.get("releaseA", "").split() if k == 0 else []
            rb = rel.get("releaseB", "").split() if k == len(chain) - 2 else []
            if ra or rb:
                m.def_releases(sub, *[d in ra for d in DOFS], *[d in rb for d in DOFS])
            if name in weighted:
                for axis, gv in zip(("FX", "FY", "FZ"), g):
                    if gv != 0:
                        m.add_member_dist_load(sub, axis, mpm * gv, mpm * gv)
    for sup in case["supports"]:
        if isinstance(sup, str):
            if sup in used:
                m.def_support(sup, True, True, True, True, True, True)
            continue
        if sup["node"] not in used:
            continue
        fixed = sup.get("fixed", "").split()
        m.def_support(sup["node"], *[d in fixed for d in DOFS])
        for dof, k in sup.get("springs", {}).items():
            m.def_support_spring(sup["node"], SPRING[dof], k)
    if with_loads:
        for mem, t, *w in case.get("wrenches", []):
            length = m.members[mem].L()
            for axis, v in zip(("FX", "FY", "FZ", "MX", "MY", "MZ"), w):
                if v != 0:
                    m.add_member_pt_load(mem, axis, v, t * length)
    if robot:
        m.add_node("COM", *robot["com"])
        m.add_section("rsec", area, inertia, inertia, 2 * inertia)
        for i in range(len(robot["grips"])):
            m.add_member(f"R{i}", "COM", f"G{i}", "rigid", "rsec")
        m.add_node_load("COM", "FX", robot["massKg"] * g[0])
        m.add_node_load("COM", "FY", robot["massKg"] * g[1])
        m.add_node_load("COM", "FZ", robot["massKg"] * g[2])
    m.analyze_linear(check_statics=False)
    return m


def node_values(m, name, kind):
    n = m.nodes[name]
    c = "Combo 1"
    if kind == "disp":
        return [n.DX[c], n.DY[c], n.DZ[c], n.RX[c], n.RY[c], n.RZ[c]]
    return [n.RxnFX[c], n.RxnFY[c], n.RxnFZ[c], n.RxnMX[c], n.RxnMY[c], n.RxnMZ[c]]


def main():
    spec = json.loads((FIX / "reference_cases.json").read_text())
    rows = []
    for case in spec["cases"]:
        names = [mm[0] for mm in case["members"]]
        stages = case.get("stages", [names])
        total = {}
        active = []
        for k, added in enumerate(stages):
            active = active + added
            last = k == len(stages) - 1
            m = analyse(case, spec, active, set(added), with_loads=last)
            sups = [s if isinstance(s, str) else s["node"] for s in case["supports"]]
            for name in dict.fromkeys(case["outputs"] + sups):  # a node can be an output and a support
                if name not in m.nodes:
                    continue
                for kind in (["disp"] if name in case["outputs"] else []) + (["reaction"] if name in sups else []):
                    v = node_values(m, name, kind)
                    old = total.get((name, kind), [0.0] * 6)
                    total[(name, kind)] = [a + b for a, b in zip(old, v)]
        for name in case["outputs"]:
            rows.append([case["id"], name, "disp"] + [f"{v:.12e}" for v in total[(name, "disp")]])
        for s in case["supports"]:
            name = s if isinstance(s, str) else s["node"]
            rows.append([case["id"], name, "reaction"] + [f"{v:.12e}" for v in total[(name, "reaction")]])
    with open(FIX / "reference_pynite.csv", "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["case", "node", "kind", "x", "y", "z", "rx", "ry", "rz"])
        w.writerows(rows)


if __name__ == "__main__":
    main()
