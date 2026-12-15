"""Tile stills into one storyboard PNG (4 columns, 640 x 360 panels, 6 px gap, Dark #111214 background).

Usage: python3 storyboard.py out.png still1.png still2.png ...
"""
import sys
from PIL import Image

out, *files = sys.argv[1:]
W, H, GAP, COLS = 640, 360, 6, 4
rows = -(-len(files) // COLS)
sheet = Image.new("RGB", (COLS * W + (COLS + 1) * GAP, rows * H + (rows + 1) * GAP), "#111214")
for i, f in enumerate(files):
    tile = Image.open(f).convert("RGB").resize((W, H), Image.LANCZOS)
    sheet.paste(tile, (GAP + (i % COLS) * (W + GAP), GAP + (i // COLS) * (H + GAP)))
sheet.save(out)
