"""Finish the pick (or place) camera calibration from REF + CALX only (no CALY jog).

Why this is enough: the camera looks down at the stones, and the plane basis (u, v) is built
with u x v = n0 = towards the camera = up, the same handedness as base X x Y = Z. So plane mm ->
base mm is a pure 2D rotation (det +1). One jog along base X fixes that rotation, and to_offsets
only ever uses the rotation part of M.

    python tools/cal_xonly.py            # pick (calib/pick_cam.json)
    python tools/cal_xonly.py --place    # place (calib/place_cam.json)

    # better: use ALL stones (median shift, ~1 mm instead of ~4 mm noise). Both frames saved with --save.
    python tools/cal_xonly.py --ref-file data/vision/pick_show_X.npz --calx-file data/vision/pick_calx_Y.npz --jog 50
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pavebot import config as C                     # noqa: E402
from pavebot.vision.adapter import CamCalib          # noqa: E402


def shift_all_stones(cal, calib_path, ref_file, calx_file, jog):
    """Common 2D shift (plane mm) of all stones between two photos = the camera jog."""
    from pavebot.vision import adapter as V
    pts = []
    for f in (ref_file, calx_file):
        src = V.open_source(f, False)
        fr = V.grab(src)
        dets, _ = V.detect_stones(fr, ignore=V.load_ignore(calib_path, fr[2].shape))
        pts.append([(cal.plane2(d.point), float(np.dot(d.point - cal.c0, cal.n0)) * 1000) for d in dets])
    R, X = pts
    best = (0, None)
    for pr, hr in R:
        for px, hx in X:
            s = px - pr
            if abs(hx - hr) > 10 or not 0.5 * abs(jog) < np.linalg.norm(s) < 1.5 * abs(jog):
                continue
            inl = [qx - qr for qr, h1 in R for qx, h2 in X
                   if abs(h2 - h1) < 10 and np.linalg.norm((qx - qr) - s) < 6.0]
            if len(inl) > best[0]:
                best = (len(inl), inl)
    if best[0] < 5:
        raise SystemExit(f"NOT SAVED: only {best[0]} stones moved consistently. Same scene in both photos? "
                         "Nobody in view? Right --jog?")
    inl = np.array(best[1])
    med = np.median(inl, axis=0)
    spread = float(np.median(np.linalg.norm(inl - med, axis=1)))
    return med, best[0], spread


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--place", action="store_true")
    ap.add_argument("--ref-file", help="saved frame at P1 (the REF photo)")
    ap.add_argument("--calx-file", help="saved frame after the +X jog")
    ap.add_argument("--jog", type=float, help="mm jogged along base X (with --calx-file)")
    a = ap.parse_args()
    path = C.PLACE_CALIB_FILE if a.place else C.PICK_CALIB_FILE
    cal = CamCalib.load(path)
    if a.ref_file and a.calx_file:
        if not a.jog:
            raise SystemExit("--jog <mm> needed with --calx-file")
        jx = a.jog
        dX, nin, spread = shift_all_stones(cal, path, a.ref_file, a.calx_file, jx)
        print(f"  all-stones shift: {nin} stones agree, spread {spread:.1f} mm")
    else:
        if not cal.d.get("calx"):
            raise SystemExit(f"{path}: no calx yet. Run 'pick calx --jog <mm>' first.")
        jx = float(cal.d["calx"]["jog_mm"])
        dX = cal.plane2(cal.d["calx"]["point"])          # apparent stone shift, plane mm
    seen = float(np.linalg.norm(dX))
    scale = seen / abs(jx)
    if not 0.8 < scale < 1.2:
        raise SystemExit(f"NOT SAVED: the REF stone moved {seen:.1f} mm in the image for a {jx:.1f} mm jog "
                         f"(scale {scale:.2f}, need ~1.0). Camera didn't move with the jog, wrong stone matched, "
                         "or wrong --jog. Redo calx.")
    # robot +jx along base X -> stone appears to move -jx along base X
    th = math.atan2(0.0, -jx) - math.atan2(dX[1], dX[0])
    M = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    cal.d["M"] = M.tolist()
    cal.d["caly"] = None
    cal.d["check"] = {"mode": "x-only", "seen_shift_mm": round(seen, 1), "jog_mm": jx,
                      "scale": round(scale, 3), "rotation_deg": round(math.degrees(th), 1), "det": 1.0}
    cal.M = M
    cal.save(path)
    print(f"Calibration complete (x-only) -> {path}")
    print(f"  stone moved {seen:.1f} mm in the image for a {jx:.1f} mm jog (scale {scale:.3f}, expect ~1.0)")
    print(f"  plane -> base rotation {math.degrees(th):.1f} deg")
    print("Move the robot back to P1 (send.py real HOVERPICK) before 'pick test'.")


if __name__ == "__main__":
    main()
