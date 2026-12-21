"""Build the static UR10e viewer assets from the pinned Motus robot bundle."""
from pathlib import Path
import argparse
import json
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
import xml.etree.ElementTree as ET

import collada
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "src/Motus.Viewer/wwwroot/ur10e-data"
REV = "dead2f1f6f308827c8972c318046f0d6db15f8a4"
BASE = f"https://raw.githubusercontent.com/lasaths/Motus.Grasshopper/{REV}/resources/robots/ur10e_robotiq"


def fetch(folder, name):
    path = folder / name
    path.parent.mkdir(parents=True, exist_ok=True)
    print(name, flush=True)
    subprocess.run(["curl", "--max-time", "35", "-fsSL", "--retry", "3", f"{BASE}/{name}", "-o", path], check=True)
    return path


def triple(origin, key):
    return np.fromstring(origin.get(key, "0 0 0"), sep=" ")


def bake(folder, urdf):
    pieces = []
    inset = 0.0
    with (OUT / "links.bin").open("wb") as stream:
        for link in ET.parse(urdf).findall("link"):
            for visual in link.findall("visual"):
                name = link.attrib["name"]
                mesh = visual.find("geometry/mesh")
                doc = collada.Collada(str(folder / mesh.attrib["filename"]))
                origin = visual.find("origin")
                if origin is None:
                    origin = ET.Element("origin")
                r, p, y = triple(origin, "rpy")
                a, b, c = np.cos([r, p, y])
                d, e, f = np.sin([r, p, y])
                rotation = np.array([[c*b, c*e*d-f*a, c*e*a+f*d],
                                     [f*b, f*e*d+c*a, f*e*a-c*d], [-e, b*d, b*a]])
                vertices = []
                for obj in doc.scene.objects("geometry"):
                    for prim in obj.primitives():
                        if hasattr(prim, "triangleset"):
                            prim = prim.triangleset()
                        # CAD edge overlays have two indices per line, not triangle faces.
                        if prim.vertex_index.shape[-1] == 2:
                            continue
                        if prim.vertex_index.shape[-1] != 3:
                            raise ValueError(f"Unsupported primitive on {name}")
                        vertices.append(prim.vertex[prim.vertex_index].reshape(-1, 3))
                xyz = np.vstack(vertices) * (doc.assetInfo.unitmeter or 1)
                xyz = xyz * np.fromstring(mesh.get("scale", "1 1 1"), sep=" ")
                xyz = xyz @ rotation.T + triple(origin, "xyz")
                if name == "robotiq_left_finger_tip":
                    inset -= xyz[:, 0].min()
                elif name == "robotiq_right_finger_tip":
                    inset += xyz[:, 0].max()
                print(name, xyz.min(0), xyz.max(0), flush=True)
                if not np.isfinite(xyz).all() or len(xyz) % 3:
                    raise ValueError(name)
                points, indices = np.unique(xyz.astype("<f4"), axis=0, return_inverse=True)
                pieces.append(dict(name=name, vertices=len(points), indices=len(xyz)))
                points.tofile(stream)
                indices.astype("<u4").tofile(stream)
    if len(pieces) != 17:
        raise ValueError("Incomplete UR10e and 2F-85 assembly")
    (OUT / "links.json").write_text(json.dumps(pieces))
    return inset


parser = argparse.ArgumentParser()
parser.add_argument("--steel-reference", action="store_true", help="Run the separate IPE 100 envelope experiment")
parser.add_argument("--reactions", type=Path, help="Write the steel experiment reaction history to CSV")
args = parser.parse_args()
if args.reactions and not args.steel_reference:
    parser.error("--reactions requires --steel-reference")
with tempfile.TemporaryDirectory() as tmp:
    folder = Path(tmp)
    if args.steel_reference:
        OUT = folder / "steel"
    OUT.mkdir(parents=True, exist_ok=True)
    urdf = fetch(folder, "ur10e_robotiq.urdf")
    with ThreadPoolExecutor(6) as pool:
        list(pool.map(lambda mesh: fetch(folder, mesh.attrib["filename"]), ET.parse(urdf).iter("mesh")))
    inset = bake(folder, urdf)
    subprocess.run(["dotnet", "run", "--project", ROOT / "tools/ViewerPlan",
                    "-c", "Release", "--", urdf, OUT / "cycle.json", str(inset),
                    *(["--steel-reference"] if args.steel_reference else [])], check=True)
    if args.steel_reference:
        cycle = json.loads((OUT / "cycle.json").read_text())
        held = [f for f in cycle["Frames"] if f["Held"]]
        # Attach ownership ends after the stationary SET that opens the jaws.
        # A payload may lose jaw contact only when supported at the destination.
        moving = [f for f in held if f["Phase"] in ("Lift", "Transfer", "Lower")]
        opening = [f for f in held if f["Phase"] == "Release"]
        if not moving or not opening or any(f["GapMm"] != 55 for f in held if f["Phase"] != "Release"):
            raise ValueError("Missing or inconsistent IPE carry samples")
        errors = [np.linalg.norm(np.asarray(f["Block"]) - [.72, .38, .1]) for f in opening]
        if not np.all(np.isfinite(errors)) or max(errors) > .001:
            raise ValueError(f"Gripper opening away from destination, centre error {max(errors)} m")
        gaps = [f["GapMm"] for f in opening]
        if gaps != sorted(gaps) or min(gaps) < 55 or max(gaps) > 83 or max(gaps) == min(gaps):
            raise ValueError("Invalid jaw travel at release")
        print(f"Verified {len(moving)} moving samples at 55 mm and {len(opening)} opening samples, "
              f"worst FK centre error {max(errors):.8g} m")
        subprocess.run(["python3", ROOT / "tools/structures/steel_seating.py",
                        OUT / "cycle.json", OUT / "cycle.audit.json"], check=True)
        subprocess.run(["dotnet", "run", "--project", ROOT / "tools/SteelTransfer", "-c", "Release", "--",
                        ROOT / "tools/video/deformation/harness/ur10e_mass.urdf", OUT / "cycle.audit.json",
                        args.reactions or (OUT / "reactions.csv")], check=True)
