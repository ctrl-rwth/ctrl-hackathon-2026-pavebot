"""Plan frame from the PLACE camera (no X/Y jogging over the stone needed).

Needs calib/place_cam.json made with stone 1 lying at the taught place contact:
    place ref (stone 1) -> place calx (+X jog at P3) -> tools/cal_xonly.py --place
Then:
    python tools/plan_frame_cam.py
writes calib/plan_frame.json (stone 1 long axis in base) -> rebuild the plan:
    python -m pavebot.plan.plan_io
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pavebot import config as C                     # noqa: E402
from pavebot.vision.adapter import CamCalib          # noqa: E402

cal = CamCalib.load(C.PLACE_CALIB_FILE)
if not cal.complete:
    raise SystemExit(f"{C.PLACE_CALIB_FILE}: incomplete. Run place ref, place calx, tools/cal_xonly.py --place first.")
a = cal.rotation @ cal.axis2(cal.a0)                # stone 1 long axis, base frame (x, y)
ang = math.degrees(math.atan2(a[1], a[0]))
ang = (ang + 90.0) % 180.0 - 90.0                    # an axis, not a direction
C.CALIB_DIR.mkdir(exist_ok=True)
C.PLAN_FRAME_FILE.write_text(json.dumps({
    "stone1_axis_deg_base": round(ang, 2), "source": "place camera (plan_frame_cam.py)",
    "check": cal.d.get("check"), "created": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=2))
print(f"stone 1 long axis = {ang:.1f} deg in base -> {C.PLAN_FRAME_FILE}")
print("Next: python -m pavebot.plan.plan_io   (rebuilds data/plan.json with this direction)")
