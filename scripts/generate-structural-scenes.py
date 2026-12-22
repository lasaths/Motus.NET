#!/usr/bin/env python3
"""Generate and verify all 4 preplanned structural scenes for Motus.Viewer (/examples/)."""
from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT_DIR = ROOT / "src" / "Motus.Viewer" / "wwwroot" / "examples" / "preplanned"
OUT_DIR.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(ROOT / "tools" / "studio"))
import adapt_warren_plan as awp  # noqa: E402


def seg_seg_dist(a0, a1, b0, b1):
    ux, uy, uz = a1[0] - a0[0], a1[1] - a0[1], a1[2] - a0[2]
    vx, vy, vz = b1[0] - b0[0], b1[1] - b0[1], b1[2] - b0[2]
    wx, wy, wz = a0[0] - b0[0], a0[1] - b0[1], a0[2] - b0[2]
    a = ux * ux + uy * uy + uz * uz
    b = ux * vx + uy * vy + uz * vz
    c = vx * vx + vy * vy + vz * vz
    d = ux * wx + uy * wy + uz * wz
    e = vx * wx + vy * wy + vz * wz
    D = a * c - b * b
    eps = 1e-12
    sN = sD = D
    tN = tD = D
    if D < eps:
        sN, sD, tN, tD = 0.0, 1.0, e, c
    else:
        sN, tN = b * e - c * d, a * e - b * d
        if sN < 0.0:
            sN, tN, tD = 0.0, e, c
        elif sN > sD:
            sN, tN, tD = sD, e + b, c
    if tN < 0.0:
        tN = 0.0
        if -d < 0.0:
            sN = 0.0
        elif -d > a:
            sN = sD
        else:
            sN, sD = -d, a
    elif tN > tD:
        tN = tD
        if (-d + b) < 0.0:
            sN = 0.0
        elif (-d + b) > a:
            sN = sD
        else:
            sN, sD = -d + b, a
    sc = 0.0 if abs(sN) < eps else sN / sD
    tc = 0.0 if abs(tN) < eps else tN / tD
    dx = wx + sc * ux - tc * vx
    dy = wy + sc * uy - tc * vy
    dz = wz + sc * uz - tc * vz
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def rod_endpoints(pt, ax, length):
    hl = length / 2.0
    return (
        (pt[0] - ax[0] * hl, pt[1] - ax[1] * hl, pt[2] - ax[2] * hl),
        (pt[0] + ax[0] * hl, pt[1] + ax[1] * hl, pt[2] + ax[2] * hl),
    )


def col_major_trans(x, y, z):
    return [1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            round(x, 6), round(y, 6), round(z, 6), 1.0]


def build_warren_truss(out_path: Path, evidence_path: Path) -> str:
    raw_plan = json.loads(awp.PLAN_PATH.read_text(encoding="utf-8"))
    built = awp.build_scene(raw_plan, awp.PLAN_PATH)
    scene = built[0] if isinstance(built, tuple) else built

    evidence = json.loads(evidence_path.read_text(encoding="utf-8"))
    evidence_path.unlink(missing_ok=True)
    peak_disp_mm = float(evidence["peakBracedDisplacementMm"])
    bare_disp_mm = float(evidence["bareFrameDisplacementMm"])
    stage_ev = evidence["stages"]

    old_tl = scene["timeline"]
    old_u = scene["uniqueFrames"]
    stride = max(1, len(old_tl) // 360)
    sampled_indices = list(range(0, len(old_tl), stride))
    if sampled_indices[-1] != len(old_tl) - 1:
        sampled_indices.append(len(old_tl) - 1)

    # Exact truss design home poses (in Z-up) for outline-only missing rendering & Ultramarine target highlight
    design_home = {}
    for mid, na, nb in awp.MEMBERS:
        m_world = awp.along_edge(awp.NODES[na], awp.NODES[nb], awp.CANE)
        design_home[mid] = {
            "pt": awp.motus_pt(m_world),
            "ax": awp.motus_ax(m_world),
            "length": awp.CANE,
            "diameter": awp.STRUT_R * 2,
        }
    for sr in scene["staticRods"]:
        nm = sr.get("name")
        if nm in design_home:
            sr["point"] = design_home[nm]["pt"]
            sr["axis"] = design_home[nm]["ax"]
    home_rods = design_home

    # Nodes in Z-up: viewer (x, y, z) -> Z-up (x, -z, y)
    nodes_zup = {k: [round(v[0], 6), round(-v[2], 6), round(v[1], 6)] for k, v in awp.NODES.items()}
    plane_y = -awp.PLANE_Z  # -0.11 m in Z-up
    pit_z = -awp.PIT_DEPTH  # -0.25 m in Z-up
    pit_x = awp.PANEL - awp.PIT_INSET  # 0.288 m

    # Rich monochrome 3D structural context: U-shaped pit, left/right banks, abutments A (pin) & D (roller), node hubs, feed rack
    static_elements = [
        # Left & right ground banks outside the pit (top at z = 0.0)
        {"name": "bank_left",  "role": "fixture", "shape": "box", "size": [0.36, 0.56, 0.25], "matrix": col_major_trans(-pit_x - 0.18, -0.18, -0.125)},
        {"name": "bank_right", "role": "fixture", "shape": "box", "size": [0.36, 0.56, 0.25], "matrix": col_major_trans( pit_x + 0.18, -0.18, -0.125)},
        # Pit floor slab at z = -0.25
        {"name": "pit_floor",  "role": "fixture", "shape": "box", "size": [pit_x * 2 + 0.04, 0.56, 0.025], "matrix": col_major_trans(0.0, -0.18, pit_z - 0.0125)},
        # Abutment anchor columns under A (pin) and D (roller)
        {"name": "abutment_col_A", "role": "fixture", "shape": "box", "size": [0.028, 0.028, awp.POST_TOP], "matrix": col_major_trans(-awp.PANEL, plane_y, awp.POST_TOP / 2)},
        {"name": "abutment_pin_A", "role": "fixture", "shape": "box", "size": [0.068, 0.068, 0.016],       "matrix": col_major_trans(-awp.PANEL, plane_y, 0.008)},
        {"name": "abutment_col_D", "role": "fixture", "shape": "box", "size": [0.028, 0.028, awp.POST_TOP - 0.012], "matrix": col_major_trans( awp.PANEL, plane_y, (awp.POST_TOP + 0.012) / 2)},
        {"name": "abutment_roller_D_plate", "role": "fixture", "shape": "box", "size": [0.072, 0.068, 0.010], "matrix": col_major_trans(awp.PANEL, plane_y, 0.005)},
        {"name": "abutment_roller_D_bar",   "role": "fixture", "shape": "box", "size": [0.014, 0.056, 0.012], "matrix": col_major_trans(awp.PANEL, plane_y, 0.016)},
        # Material supply / feed rack outside A
        {"name": "feed_rack", "role": "fixture", "shape": "box", "size": [0.22, 0.08, awp.FEED_TOP], "matrix": col_major_trans(awp.FEED_X, -awp.FEED_Z, awp.FEED_TOP / 2)},
    ]
    # Structural node connector hubs at A, M, D, T1, T2
    for nid, npt in nodes_zup.items():
        static_elements.append({
            "name": f"hub_{nid}",
            "role": "fixture",
            "shape": "box",
            "size": [0.026, 0.026, 0.026],
            "matrix": col_major_trans(npt[0], npt[1], npt[2]),
        })

    # Temporary support props at M, T1, T2 (pit floor z = -0.25 up to node z)
    props = [
        {"nodeId": nid, "base": [nodes_zup[nid][0], nodes_zup[nid][1], pit_z], "top": nodes_zup[nid]}
        for nid in ("M", "T1", "T2")
    ]

    min_elem_clearance_m = float("inf")
    min_elem_pair = ""
    min_robot_floor_m = float("inf")

    new_unique = []
    new_tl = []
    build_order = awp.BUILD_ORDER
    total_tasks = len(build_order)
    current_task_idx = 0
    total_sampled = len(sampled_indices)
    release_start = max(1, total_sampled - 24)  # final frames show prop release to bare frame

    for new_i, old_ti in enumerate(sampled_indices):
        fr = old_u[old_tl[old_ti]]
        raw_phase = str(fr.get("phaseLabel") or fr.get("stage") or "Build")
        for idx in range(current_task_idx, total_tasks):
            if build_order[idx] in raw_phase:
                current_task_idx = idx
                break
        task_idx = current_task_idx
        active_member = build_order[task_idx]
        step_detail = raw_phase.split("·")[-1].strip() if "·" in raw_phase else raw_phase
        released = new_i >= release_start
        phase_label = (
            f"[{task_idx + 1}/{total_tasks}] {active_member} · Props released (bare frame)"
            if released else
            f"[{task_idx + 1}/{total_tasks}] {active_member} · {step_detail}"
        )

        raw_rods = fr.get("rods") or {}
        rods = {}
        for mid in build_order:
            rods[mid] = raw_rods[mid] if mid in raw_rods else {"pt": [0.0, 0.0, -1000.0], "ax": [1.0, 0.0, 0.0]}
        rods["T2D>A/z+"] = raw_rods["T2D>A/z+"] if "T2D>A/z+" in raw_rods else {"pt": [0.0, 0.0, -1000.0], "ax": [1.0, 0.0, 0.0]}

        active_home = home_rods.get(active_member)
        active_pose = rods.get(active_member)
        in_transit = False
        if active_pose and active_home and active_pose["pt"][2] > -100.0:
            in_transit = math.dist(active_pose["pt"], active_home["pt"]) > 0.008

        if in_transit and active_pose:
            ca, cb = rod_endpoints(active_pose["pt"], active_pose["ax"], awp.CANE)
            for mid in build_order:
                if mid == active_member:
                    continue
                mp = rods.get(mid)
                if not mp or mp["pt"][2] < -100.0:
                    continue
                ma, mb = rod_endpoints(mp["pt"], mp["ax"], awp.CANE)
                gap = seg_seg_dist(ca, cb, ma, mb) - (2.0 * awp.STRUT_R)
                if gap < min_elem_clearance_m:
                    min_elem_clearance_m = gap
                    min_elem_pair = f"{active_member} <-> {mid} (frame {new_i})"

        links = fr.get("links") or {}
        for ln, mat in links.items():
            if len(mat) >= 15:
                z_above_pit = mat[14] - pit_z - 0.025
                if z_above_pit < min_robot_floor_m:
                    min_robot_floor_m = z_above_pit

        m_tip = links.get("link_5") or links.get("mount")
        path_pt = [round(m_tip[12], 6), round(m_tip[13], 6), round(m_tip[14], 6)] if m_tip and len(m_tip) >= 15 else [0.0, 0.0, 0.0]

        active_seated = (active_pose is not None and active_home is not None and active_pose["pt"][2] > -100.0 and not in_transit)
        target_rod = None if active_seated or not active_home else {
            "pt": active_home["pt"],
            "ax": active_home["ax"],
            "length": active_home["length"],
            "diameter": active_home["diameter"],
        }

        cur_disp = bare_disp_mm if released else float(stage_ev.get(active_member, {}).get("displacementMm", peak_disp_mm))
        active_props = [] if released else ["M", "T1", "T2"]

        new_unique.append({
            "stage": active_member,
            "phaseLabel": phase_label,
            "closed": fr.get("closed") or [],
            "links": links,
            "rods": rods,
            "carriedRod": active_member if in_transit else None,
            "pathPoint": path_pt,
            "targetRod": target_rod,
            "activeProps": active_props,
            "telemetry": {
                "displacementMm": round(cur_disp, 3),
            },
        })
        new_tl.append(new_i)

    if not math.isfinite(min_elem_clearance_m) or min_elem_clearance_m <= 0.0:
        raise RuntimeError(f"Warren truss cane-to-cane collision: {min_elem_clearance_m * 1000:.2f} mm ({min_elem_pair})")

    scene["id"] = "warren-truss"
    scene["title"] = "Bamboo Warren Truss · 7 Members"
    scene["subtitle"] = "7-member Warren truss over pit · Pin A / Roller D · Temporary props M, T1, T2"
    scene["fps"] = 30
    scene["grippers"] = [
        {"key": "L", "label": "L-GRIP"},
        {"key": "R", "label": "R-GRIP"},
    ]
    scene["refPlane"] = {"center": [0.0, -0.15, pit_z], "halfSize": 1.0}
    scene["camera"] = {"target": [0.0, -0.12, 0.16], "dist": 1.85, "elevDeg": 20.0, "azDeg": -125.0, "fov": 30.0}
    scene["structural"] = {
        "section": "Bamboo Ø14 mm · Pin A / Roller D",
        "peakDisplacementMm": round(peak_disp_mm, 3),
        "bareFrameDisplacementMm": round(bare_disp_mm, 3),
        "minRobotClearanceMm": round(max(0.0, min_robot_floor_m * 1000.0), 2),
        "minElementClearanceMm": round(min_elem_clearance_m * 1000.0, 2),
        "propsActive": 3,
    }
    scene["props"] = props
    scene["staticElements"] = static_elements
    scene["timeline"] = new_tl
    scene["uniqueFrames"] = new_unique

    out_path.write_text(json.dumps(scene, separators=(",", ":")), encoding="utf-8")
    return (
        f"frames={len(new_tl)}, peakBracedDisp={peak_disp_mm:.3f} mm, bareDisp={bare_disp_mm:.3f} mm, "
        f"minRobotPitClearance={min_robot_floor_m * 1000:.2f} mm, "
        f"minElementClearance={min_elem_clearance_m * 1000:.2f} mm ({min_elem_pair})"
    )


def main() -> None:
    subprocess.run(
        [
            "dotnet", "run",
            "--project", str(ROOT / "tools" / "StructuralScenes" / "StructuralScenes.csproj"),
            "-c", "Release",
            "--", str(ROOT), str(OUT_DIR),
        ],
        check=True,
    )
    warren_report = build_warren_truss(OUT_DIR / "warren-truss.json", OUT_DIR / "warren-structural-evidence.json")
    print(f"[warren-truss]       {warren_report}")

    manifest = [
        {
            "id": "portal-frame-place",
            "label": "PORTAL BAY",
            "title": "UR10e · Steel Portal Bay",
            "subtitle": "IPN 120 lintel placement · Articulated UR10e + 2F-85 CAD",
            "file": "preplanned/portal-frame-place.json",
        },
        {
            "id": "warren-truss",
            "label": "WARREN TRUSS",
            "title": "Bamboo Warren Truss · 7 Members",
            "subtitle": "7-member Warren truss over pit · Pin A / Roller D · Props M, T1, T2",
            "file": "preplanned/warren-truss.json",
        },
        {
            "id": "pinned-beam-sweep",
            "label": "BEAM FLEX",
            "title": "Pinned Beam · Circular Sweep",
            "subtitle": "Simply-supported Ø30 mm bamboo beam · Live Euler-Bernoulli flex",
            "file": "preplanned/pinned-beam-sweep.json",
        },
        {
            "id": "bamboo-bay-place",
            "label": "BAY PLACE",
            "title": "Bamboo Arm · Bay Placement",
            "subtitle": "5-DOF articulated arm · Host pole & carried strut",
            "file": "preplanned/bamboo-bay-place.json",
        },
    ]
    (OUT_DIR / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"[manifest.json]      wrote {len(manifest)} scenes to {OUT_DIR / 'manifest.json'}")


if __name__ == "__main__":
    main()
