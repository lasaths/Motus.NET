"""Build the static UR10e viewer assets from the pinned Motus robot bundle."""
from pathlib import Path
import json
import os
import shutil
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
import xml.etree.ElementTree as ET

import collada
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "src/Motus.Viewer/wwwroot/ur10e-data"
BUNDLE = ROOT / "resources/robots/ur10e_robotiq"
UR = "https://raw.githubusercontent.com/UniversalRobots/Universal_Robots_ROS2_Description/d2d53bb3dd80ff343852c01464474fd2aee18453"
ROBOTIQ = "https://raw.githubusercontent.com/PickNikRobotics/ros2_robotiq_gripper/5cede13bf15d66c016931e9b1da559599c982f9e"


def fetch(folder, name):
    if name.startswith("meshes/ur10e/"):
        url = f"{UR}/{name}"
    elif name.startswith("meshes/robotiq_2f85/visual/"):
        url = f"{ROBOTIQ}/robotiq_description/meshes/visual/2f_85/{Path(name).name}"
    else:
        raise ValueError(f"Unknown CAD source {name}")
    path = folder / name
    path.parent.mkdir(parents=True, exist_ok=True)
    print(name, flush=True)
    subprocess.run(["curl", "--max-time", "35", "-fsSL", "--retry", "3", url, "-o", path], check=True)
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


with tempfile.TemporaryDirectory() as tmp:
    folder = Path(tmp)
    OUT.mkdir(parents=True, exist_ok=True)
    if source := os.environ.get("MOTUS_UR10E_BUNDLE"):
        folder = Path(source).resolve()
        urdf = folder / "ur10e_robotiq.urdf"
    else:
        urdf = folder / "ur10e_robotiq.urdf"
        shutil.copyfile(BUNDLE / urdf.name, urdf)
        with ThreadPoolExecutor(6) as pool:
            list(pool.map(lambda mesh: fetch(folder, mesh.attrib["filename"]), ET.parse(urdf).iter("mesh")))
    inset = bake(folder, urdf)
    subprocess.run(["dotnet", "run", "--project", ROOT / "tools/ViewerPlan",
                    "-c", "Release", "--", urdf, OUT / "cycle.json", str(inset)], check=True)
