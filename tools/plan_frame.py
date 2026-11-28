"""
Plan-frame calibration: which way does stone 1's long axis point in the robot base frame?

On the real robot (2 minutes):
  1. Lay stone 1 with FinalRun (it goes exactly to the taught place contact).
  2. Pendant, tool0 / wobj0, Linear: put the flange centre over the MIDDLE of one SHORT edge
     of stone 1 -> note X Y (point A).
  3. Same over the middle of the OTHER short edge -> note X Y (point B).
     (A -> B runs along the long axis.)
  4. python tools/plan_frame.py --a XA YA --b XB YB
     -> writes calib/plan_frame.json, then rebuild the plan: python -m pavebot.plan.plan_io
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from pavebot import config as C   # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--a", nargs=2, type=float, required=True, metavar=("X", "Y"))
ap.add_argument("--b", nargs=2, type=float, required=True, metavar=("X", "Y"))
a = ap.parse_args()

dx, dy = a.b[0] - a.a[0], a.b[1] - a.a[1]
length = math.hypot(dx, dy)
ang = math.degrees(math.atan2(dy, dx))
ang = (ang + 90) % 180 - 90           # long axis is a direction, not a vector
if abs(length - C.STONE_L_MM) > 30:
    print(f"WARNING: A-B is {length:.0f} mm, a stone is {C.STONE_L_MM:.0f} mm long. Points on the short edges?")
C.CALIB_DIR.mkdir(exist_ok=True)
C.PLAN_FRAME_FILE.write_text(json.dumps({
    "stone1_axis_deg_base": round(ang, 2), "point_a": a.a, "point_b": a.b,
    "created": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=2))
print(f"stone 1 long axis = {ang:.1f} deg in base frame -> {C.PLAN_FRAME_FILE}")
