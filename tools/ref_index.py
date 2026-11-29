"""Which index in a saved P1 photo is the stone at the pick spot? Uses the previous REF (calib file).

    python tools/ref_index.py data/vision/pick_show_HHMMSS.npz

Prints the index of the stone nearest (sideways) to the old REF position, and how far it is.
Run it BEFORE 'pick ref' (pick ref overwrites the calib file).
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pavebot import config as C                     # noqa: E402
from pavebot.vision import adapter as V             # noqa: E402

if len(sys.argv) != 2:
    raise SystemExit(__doc__)
cal = V.CamCalib.load(C.PICK_CALIB_FILE)
src = V.open_source(sys.argv[1], False)
frame = V.grab(src)
dets, _ = V.detect_stones(frame, ignore=V.load_ignore(C.PICK_CALIB_FILE, frame[2].shape))
if not dets:
    raise SystemExit("no stones found in that photo")
side = sorted((float(np.linalg.norm(cal.plane2(d.point))), d) for d in dets)  # sideways distance, mm
best_mm, best = side[0]
second = side[1][0] if len(side) > 1 else float("inf")
print(f"REF index = {best.index}   ({best_mm:.0f} mm sideways from the old REF, next stone {second:.0f} mm, "
      f"height {best.info.get('hoehe_m')} m)")
print(f"python -m pavebot.vision.adapter pick ref --file {sys.argv[1]} --index {best.index}")
