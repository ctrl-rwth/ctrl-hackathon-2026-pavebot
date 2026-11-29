"""Which stone is NEW between two photos from the same pose? (finds stone 1 at P3 automatically)

    python tools/new_stone.py data/vision/place_show_BEFORE.npz data/vision/place_show_AFTER.npz

Prints the index (in the AFTER photo) of the only stone that has no match within 30 mm in BEFORE,
and the ready-made 'place ref' line.
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pavebot.vision import adapter as V             # noqa: E402

if len(sys.argv) != 3:
    raise SystemExit(__doc__)
before, after = sys.argv[1], sys.argv[2]
fb = V.grab(V.open_source(before, False))
fa = V.grab(V.open_source(after, False))
dets, raw = V.detect_stones(fa)
xb, gb = fb[0], fb[2]
new = []
for d, r in zip(dets, raw):
    m = r["inside_px"] & gb & np.isfinite(xb).all(-1)
    if m.sum() < 15:
        continue
    drop = float(np.median((xb[m] - d.point) @ (d.normal / np.linalg.norm(d.normal))))   # m, before vs now
    if drop < -0.05:          # same pixels were >= 5 cm lower before -> this stone was put there
        new.append((d, drop))
if len(new) != 1:
    raise SystemExit(f"STOP: {len(new)} new stones found (need exactly 1): "
                     f"{[(d.index, round(-dr * 1000)) for d, dr in new]} (index, mm). "
                     "Same pose for both photos? Nobody in view? Nothing else moved?")
d, drop = new[0]
print(f"new stone = index {d.index} (was {-drop * 1000:.0f} mm lower before, score {d.info.get('score')})")
print(f"python -m pavebot.vision.adapter place ref --file {after} --index {d.index}")
