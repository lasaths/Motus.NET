"""Prepare the published Blazor wwwroot for a GitHub Pages project site."""
import re
import sys
from pathlib import Path
from urllib.parse import urljoin

root = Path(sys.argv[1])
base = sys.argv[2]
if not re.fullmatch(r"/[A-Za-z0-9_.-]+/", base) or base in ("/./", "/../"):
    raise SystemExit("Expected a single project path with leading and trailing slashes")

index = root / "index.html"
html = index.read_text(encoding="utf-8-sig")
if html.count('<base href="/"') != 1:
    raise SystemExit("Unexpected Blazor base path")
html = html.replace('<base href="/"', f'<base href="{base}"')
if not (root / "Motus.Viewer.styles.css").exists():
    html = html.replace('<link href="Motus.Viewer.styles.css" rel="stylesheet" />', '')
assets = re.findall(r'<(?:script|link)\b[^>]*?\b(?:src|href)="([^"]+)"', html)
assets += [
    "js/ur-transfer.js",
    "fixtures/bamboo_icd/bamboo_icd.urdf",
    "_framework/blazor.boot.json",
    "examples/index.html",
    "examples/andura.css",
    "examples/viewer.css",
    "examples/viewer.js",
    "examples/preplanned/manifest.json",
    "ur10e-data/links.json",
    "ur10e-data/links.bin",
]
for path in assets:
    if urljoin(base, path) != base + path or not (root / path).is_file():
        raise SystemExit(f"Invalid or missing viewer asset: {path}")

# Serve the app shell at all known routes, including direct refreshes.
for route in ("", "bamboo", "bamboo-truss", "ur10e"):
    target = root / route / "index.html"
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(html, encoding="utf-8")
    # Stale precompressed copies may still contain the original base.
    for suffix in (".br", ".gz"):
        Path(str(target) + suffix).unlink(missing_ok=True)
(root / ".nojekyll").touch()
