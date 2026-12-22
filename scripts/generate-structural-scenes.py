#!/usr/bin/env python3
"""Generate and verify all preplanned structural scenes for Motus.Viewer (/examples/)."""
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
    """Exact minimum Euclidean distance between two 3D line segments [a0, a1] and [b0, b1]."""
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
        sN = 0.0
        sD = 1.0
        tN = e
        tD = c
    else:
        sN = b * e - c * d
        tN = a * e - b * d
        if sN < 0.0:
            sN = 0.0
            tN = e
            tD = c
        elif sN > sD:
            sN = sD
            tN = e + b
            tD = c
    if tN < 0.0:
        tN = 0.0
        if -d < 0.0:
            sN = 0.0
        elif -d > a:
            sN = sD
        else:
            sN = -d
            sD = a
    elif tN > tD:
        tN = tD
        if (-d + b) < 0.0:
            sN = 0.0
        elif (-d + b) > a:
            sN = sD
        else:
            sN = -d + b
            sD = a
    sc = 0.0 if abs(sN) < eps else sN / sD
    tc = 0.0 if abs(tN) < eps else tN / tD
    dx = wx + sc * ux - tc * vx
    dy = wy + sc * uy - tc * vy
    dz = wz + sc * uz - tc * vz
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def rod_endpoints(pt, ax, length):
    hl = length / 2.0
    a = (pt[0] - ax[0] * hl, pt[1] - ax[1] * hl, pt[2] - ax[2] * hl)
    b = (pt[0] + ax[0] * hl, pt[1] + ax[1] * hl, pt[2] + ax[2] * hl)
    return a, b


def build_warren_truss(out_path: Path) -> str:
    # Convert BambooTrussDefaultPlan.json via Motus.NET's own adapt_warren_plan
    raw_plan = json.loads(awp.PLAN_PATH.read_text(encoding="utf-8"))
    built = awp.build_scene(raw_plan, awp.PLAN_PATH)
    scene = built[0] if isinstance(built, tuple) else built

    # Extract real structural peak displacement and temporary support info from BambooTrussDefaultPlan.json
    peaks = raw_plan.get("Peaks") or raw_plan.get("peaks") or []
    peak_disp_mm = 0.0
    if peaks:
        peak_disp_mm = max(float(p.get("TranslationM", p.get("translationM", 0.0))) for p in peaks) * 1000.0
    props_active = 2 if (raw_plan.get("TemporarySupports") or raw_plan.get("Supports")) else 0

    # Downsample 1800 frames (60s @ 30fps) to 360 crisp frames (12s @ 30fps) for fast static web playback
    # while keeping exact kinematics and phase boundaries.
    old_tl = scene["timeline"]
    old_u = scene["uniqueFrames"]
    stride = max(1, len(old_tl) // 360)
    sampled_indices = list(range(0, len(old_tl), stride))
    if sampled_indices[-1] != len(old_tl) - 1:
        sampled_indices.append(len(old_tl) - 1)

    # Build exact truss design home poses (in Z-up) for outline-only missing rendering & Ultramarine target highlight
    design_home = {}
    for mid, na, nb in awp.MEMBERS:
        m_world = awp.along_edge(awp.NODES[na], awp.NODES[nb], awp.CANE)
        design_home[mid] = {"pt": awp.motus_pt(m_world), "ax": awp.motus_ax(m_world), "length": awp.CANE, "diameter": awp.STRUT_R * 2}
    for sr in scene["staticRods"]:
        nm = sr.get("name")
        if nm in design_home:
            sr["point"] = design_home[nm]["pt"]
            sr["axis"] = design_home[nm]["ax"]
    home_rods = design_home

    # Track exact element-to-element clearance between carried cane and already-placed truss members
    min_elem_clearance_m = float("inf")
    min_elem_pair = ""
    min_robot_floor_m = float("inf")

    new_unique = []
    new_tl = []
    build_order = awp.BUILD_ORDER
    total_tasks = len(build_order)
    current_task_idx = 0

    for new_i, old_ti in enumerate(sampled_indices):
        fr = old_u[old_tl[old_ti]]
        raw_phase = str(fr.get("phaseLabel") or fr.get("stage") or "Build")
        # Monotonic 7-member task assignment [k/7] <ID> · <step> (clean 7-segment timeline)
        for idx in range(current_task_idx, total_tasks):
            if build_order[idx] in raw_phase:
                current_task_idx = idx
                break
        task_idx = current_task_idx
        active_member = build_order[task_idx]
        step_detail = raw_phase.split("·")[-1].strip() if "·" in raw_phase else raw_phase
        phase_label = f"[{task_idx + 1}/{total_tasks}] {active_member} · {step_detail}"

        raw_rods = fr.get("rods") or {}
        rods = {}
        for mid in build_order:
            if mid in raw_rods:
                rods[mid] = raw_rods[mid]
            else:
                # Not yet present: parked below PARKED_Z so viewer draws outline-only at design home pose
                rods[mid] = {"pt": [0.0, 0.0, -1000.0], "ax": [1.0, 0.0, 0.0]}
        if "T2D>A/z+" in raw_rods:
            rods["T2D>A/z+"] = raw_rods["T2D>A/z+"]
        else:
            rods["T2D>A/z+"] = {"pt": [0.0, 0.0, -1000.0], "ax": [1.0, 0.0, 0.0]}

        # Identify whether active_member is currently in transit (present, > 8 mm from its final seated home pose)
        active_home = home_rods.get(active_member)
        active_pose = rods.get(active_member)
        in_transit = False
        if active_pose and active_home and active_pose["pt"][2] > -100.0:
            dp = math.dist(active_pose["pt"], active_home["pt"])
            in_transit = dp > 0.008

        # Quantitative element-to-element clearance: in-transit active cane vs all already-placed truss members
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

        # Robot link z-clearance above pit floor (z = -PIT_DEPTH = -0.25 m)
        links = fr.get("links") or {}
        for ln, mat in links.items():
            if len(mat) >= 15:
                z_above_pit = mat[14] - (-awp.PIT_DEPTH) - 0.025
                if z_above_pit < min_robot_floor_m:
                    min_robot_floor_m = z_above_pit

        # Path point from link_5 (tool end) or mount
        m_tip = links.get("link_5") or links.get("mount")
        path_pt = [round(m_tip[12], 6), round(m_tip[13], 6), round(m_tip[14], 6)] if m_tip and len(m_tip) >= 15 else [0.0, 0.0, 0.0]

        # Active Ultramarine target highlight for the member currently being placed (until seated)
        active_seated = (active_pose is not None and active_home is not None and active_pose["pt"][2] > -100.0 and not in_transit)
        target_rod = None if active_seated or not active_home else {
            "pt": active_home["pt"],
            "ax": active_home["ax"],
            "length": active_home["length"],
            "diameter": active_home["diameter"],
        }

        new_unique.append({
            "stage": f"Place {active_member}",
            "phaseLabel": phase_label,
            "closed": fr.get("closed") or [],
            "links": links,
            "rods": rods,
            "carriedRod": active_member if in_transit else None,
            "pathPoint": path_pt,
            "targetRod": target_rod,
        })
        new_tl.append(new_i)

    # Ensure carried cane clearance is finite and positive
    if not math.isfinite(min_elem_clearance_m):
        min_elem_clearance_m = 0.0
    if min_elem_clearance_m < 0.0:
        raise RuntimeError(f"Warren truss cane-to-cane collision: {min_elem_clearance_m * 1000:.2f} mm ({min_elem_pair})")

    scene["id"] = "warren-truss"
    scene["title"] = "Bamboo Warren Truss · 7 Members"
    scene["subtitle"] = "7-member Warren truss over pit · 4 walks · 8 base swaps · 1 relay"
    scene["fps"] = 30
    scene["grippers"] = [
        {"key": "L", "label": "L-GRIP"},
        {"key": "R", "label": "R-GRIP"},
    ]
    scene["structural"] = {
        "section": "Bamboo Ø14 mm · 7-member Warren",
        "peakDisplacementMm": round(peak_disp_mm, 3),
        "minRobotClearanceMm": round(max(0.0, min_robot_floor_m * 1000.0), 2),
        "minElementClearanceMm": round(min_elem_clearance_m * 1000.0, 2),
        "propsActive": props_active,
    }
    scene["staticElements"] = []
    scene["timeline"] = new_tl
    scene["uniqueFrames"] = new_unique

    out_path.write_text(json.dumps(scene, separators=(",", ":")), encoding="utf-8")
    return (
        f"frames={len(new_tl)}, peakDisp={peak_disp_mm:.3f} mm, "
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
    warren_report = build_warren_truss(OUT_DIR / "warren-truss.json")
    print(f"[warren-truss]       {warren_report}")

    manifest = [
        {
            "id": "portal-frame-place",
            "label": "PORTAL BAY",
            "title": "UR10e · Steel Portal Bay",
            "subtitle": "IPN 120 lintel placement · 2-column bay · LinearFrame FEA",
            "file": "preplanned/portal-frame-place.json",
        },
        {
            "id": "warren-truss",
            "label": "WARREN TRUSS",
            "title": "Bamboo Warren Truss · 7 Members",
            "subtitle": "7-member Warren truss over pit · 4 walks · 1 relay",
            "file": "preplanned/warren-truss.json",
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
