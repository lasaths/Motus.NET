"""Reproduce the two independent frame snapshots without writing into the checkout."""
import csv
import json
import math
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
FIX = Path("tests/fixtures/structures")


def planar(text):
    rows = {}
    for line in re.findall(r"\[InlineData\(([^)]+)\)\]", text):
        values = list(map(float, line.split(",")))
        key = tuple(values[:4])
        if len(values) != 8 or key in rows:
            raise ValueError(f"Bad or duplicate planar case {line}")
        rows[key] = values[4:]
    if len(rows) != 24:
        raise ValueError("Expected 24 planar cases")
    return rows


def spatial(path):
    rows = {}
    with path.open(newline="") as stream:
        reader = csv.reader(stream)
        if next(reader) != "case,node,kind,x,y,z,rx,ry,rz".split(","):
            raise ValueError(f"Unexpected columns in {path}")
        for row in reader:
            key = tuple(row[:3])
            if len(row) != 9 or key in rows or row[2] not in ("disp", "reaction"):
                raise ValueError(f"Bad or duplicate spatial row {row}")
            rows[key] = list(map(float, row[3:]))
    return rows


def compare(label, expected, actual, keys, group):
    if expected.keys() != keys or actual.keys() != keys:
        raise ValueError(f"{label} fixture keys differ: {expected.keys() ^ keys}, {actual.keys() ^ keys}")
    maxima = {}
    for key, row in expected.items():
        for i, (x, y) in enumerate(zip(row, actual[key], strict=True)):
            if not math.isfinite(x) or not math.isfinite(y):
                raise ValueError(f"{label} non-finite result at {key} column {i}")
            unit, tol = group(key, row, i)
            error = abs(x - y)
            if error > tol:
                raise ValueError(f"{label} {key} column {i}: {y} vs {x}, limit {tol} {unit}")
            maxima[unit] = max(maxima.get(unit, 0), error)
    print(f"{label}: {len(keys)} rows, maximum absolute snapshot differences {maxima}", flush=True)


def main():
    source = ROOT / "tests/Motus.Core.Tests/StructuralReferenceTests.cs"
    output = subprocess.check_output([sys.executable, ROOT / "scripts/structures/reference_beam.py"], text=True)
    keys = {(l, s, p, f) for l in (1, 2, 3) for s in (0, 1) for p in (0, 1) for f in (0, 250)}
    compare("SciPy", planar(source.read_text()), planar(output), keys,
            lambda k, row, i: (("m", "rad", "N", "Nm")[i], 1e-10 if i < 2 else 1e-7))

    cases = json.loads((ROOT / FIX / "reference_cases.json").read_text())["cases"]
    keys = set()
    for case in cases:
        keys.update((case["id"], node, "disp") for node in case["outputs"])
        keys.update((case["id"], s if isinstance(s, str) else s["node"], "reaction")
                    for s in case["supports"])

    if len(cases) != 7 or len(keys) != 25:
        raise ValueError("Expected seven spatial cases and 25 distinct output rows")

    def tolerance(key, row, i):
        scale = max(map(abs, row[:3] if i < 3 else row[3:]))
        units = ("m", "rad") if key[2] == "disp" else ("N", "Nm")
        return units[i // 3], scale * (1e-4 if key[0] == "dualgrip" else 1e-6)

    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        generator = Path("tools/structures/pynite_reference.py")
        for path in (generator, FIX / "reference_cases.json"):
            (folder / path.parent).mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / path, folder / path)
        subprocess.run([sys.executable, folder / generator], cwd=folder, check=True)
        csv_path = FIX / "reference_pynite.csv"
        compare("PyNite", spatial(ROOT / csv_path), spatial(folder / csv_path), keys, tolerance)


if __name__ == "__main__":
    main()
