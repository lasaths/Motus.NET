#!/usr/bin/env python3
"""Regenerate the NuGet icon from the approved Motus 05B vector (requires Inkscape)."""
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

assets = Path(__file__).resolve().parent
master = ET.parse(assets / "motus-mark.svg").getroot()
main_path = master.find("{http://www.w3.org/2000/svg}path")
if main_path is None:
    raise ValueError("The Motus master must contain one outline path.")

# A transparent 4 px boundary and a solid cobalt tile keep the white mark
# legible over both light and dark NuGet client backgrounds.
tile = ET.Element("svg", {
    "xmlns": "http://www.w3.org/2000/svg", "width": "128", "height": "128",
    "viewBox": "0 0 128 128",
})
ET.SubElement(tile, "rect", {
    "x": "4", "y": "4", "width": "120", "height": "120", "rx": "26", "fill": "#2F36DD",
})
mark = ET.SubElement(tile, "svg", {
    "x": "16", "y": "16", "width": "96", "height": "96", "viewBox": master.attrib["viewBox"],
})
ET.SubElement(mark, "path", {"fill": "#FFFFFF", "d": main_path.attrib["d"]})

with TemporaryDirectory() as work:
    source = Path(work) / "icon.svg"
    ET.ElementTree(tile).write(source, encoding="utf-8")
    subprocess.run([
        "inkscape", str(source), "--export-width=128",
        f"--export-filename={assets / 'motus-package-icon.png'}",
    ], check=True)
