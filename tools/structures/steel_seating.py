"""Independent sampled checks for the IPE transfer fixture. All dimensions in metres."""
import itertools
import json
from pathlib import Path
import sys
import numpy as np

HALF = np.array([.300, .0275, .050])
CORNERS = np.array(list(itertools.product((-1, 1), repeat=3))) * HALF
POSE_LIMIT = .001
CONTACT_TOL = 1e-6
STATIONS = {"source": -.38, "destination": .38}


def check_pose(transform, phase, owner):
    """Enclose the moving solid on world axes. Fail closed on unresolved overlap."""
    if transform.shape != (4, 4) or not np.isfinite(transform).all():
        raise ValueError("Non-finite or incomplete workpiece transform")
    rotation = transform[:3, :3]
    if (np.max(np.abs(rotation.T @ rotation - np.eye(3))) > 1e-8
            or np.linalg.det(rotation) <= 0
            or np.max(np.abs(transform[3] - [0, 0, 0, 1])) > 1e-10):
        raise ValueError("Invalid rigid workpiece transform")
    corners = CORNERS @ rotation.T + transform[:3, 3]
    lower, upper = corners.min(axis=0), corners.max(axis=0)
    error = 0.
    for name, y in STATIONS.items():
        required = owner == name
        permitted = required or (owner == "arm" and (
            (name == "source" and phase in ("Close jaws", "Attach", "Lift"))
            or (name == "destination" and phase == "Lower")))
        station_lo = np.array([.72 - .13, y - .13, 0.])
        station_hi = np.array([.72 + .13, y + .13, .05])
        separated = np.any(lower > station_hi + CONTACT_TOL) or np.any(upper < station_lo - CONTACT_TOL)
        if separated and not required:
            continue
        if not permitted:
            raise ValueError(f"Unresolved envelope contact with {name} during {phase}")
        target = CORNERS + [.72, y, .1]
        error = float(np.linalg.norm(corners - target, axis=1).max())
        if error > POSE_LIMIT:
            raise ValueError(f"Corner error {error:.8g} m at {name} during {phase}")
        bottom = corners[CORNERS[:, 2] < 0, 2]
        if np.max(np.abs(bottom - station_hi[2])) > CONTACT_TOL:
            raise ValueError(f"Unseated lower face at {name} during {phase}")
    return error


def verify(cycle, audit):
    tcp = audit["Names"].index("tool0")
    offset = np.asarray(audit["ToolToPayload"]).reshape(4, 4)
    previous = -1
    owners = ["source", "arm", "destination"]
    errors = []
    release = None
    for frame, sample in zip(cycle["Frames"], audit["Frames"], strict=True):
        if frame["Time"] != sample["Time"]:
            raise ValueError("Mismatched timestamps")
        owner = sample["Owner"]
        current = owners.index(owner)
        if current not in (previous, previous + 1):
            raise ValueError("Unexpected change in gravity support")
        previous = current
        phase = frame["Phase"]
        if (owner == "arm" and not frame["Held"]) or (frame["Held"] and owner == "source"):
            raise ValueError("Attachment and support disagree")
        if frame["Held"] and ((phase == "Release") != (owner == "destination")):
            raise ValueError("Unsupported payload")
        if frame["Held"]:
            pose = np.asarray(sample["Links"][tcp]).reshape(4, 4) @ offset
            if phase == "Release":
                release = pose
        elif owner == "destination":
            if release is None:
                raise ValueError("No measured release pose")
            pose = release
        else:
            pose = np.eye(4)
            pose[:3, 3] = [.72, -.38, .1]
        raw_block = np.asarray(frame["Block"], dtype=float)
        block_xyz = raw_block.reshape(4, 4)[:3, 3] if raw_block.size == 16 else raw_block
        if not np.linalg.norm(pose[:3, 3] - block_xyz) <= POSE_LIMIT:
            raise ValueError("Discontinuous workpiece centre")
        errors.append(check_pose(pose, phase, owner))
    if previous != 2 or release is None:
        raise ValueError("Incomplete ownership history")
    return max(errors)


if __name__ == "__main__":
    cycle, audit = [json.loads(Path(arg).read_text()) for arg in sys.argv[1:]]
    print(f"Worst seated corner error {verify(cycle, audit):.9g} m")
