"""
Vision adapter: team detection (stein_erkennung.py / luecken.py, UNCHANGED) -> robot offsets.

The camera sits on the arm, and every photo is taken standing still at the same taught pose
(P1 = HoverPick for picking, P3 = HoverPlace for placing). That pose is repeatable, so the
camera frame there is a fixed frame and a 2D calibration on the stone-top plane is enough:

  REF   one stone exactly where the robot's taught contact is
        (pick: a stone under jPickTouch; place: stone 1 laid by FinalRun at jPlaceTouch)
        -> its centre c0, long axis a0 and top-plane normal n0 (camera frame) are stored.
  CALX  jog the robot +JOG mm (default 100) along base X (Linear, orientation unchanged), photo
  CALY  back, jog +JOG mm along base Y, photo
        -> the stone's apparent shifts give M (2x2): plane mm -> base mm. Only its rotation part
           is used (plane mm -> base mm is a rotation); its scale (~1.0) is a plausibility check.

Afterwards, for any stone seen from the same photo pose:
    dx, dy = R * (stone - c0) in the plane,  dz = height above the REF stone top,
    yaw    = SIGN * (angle of the stone axis - angle of a0), both mapped through R = rot(M),
which is exactly what PICK;dx;dy;dz;yaw / PLACE;dx;dy;dz;yaw expect.
No camera metres ever leave this module, and nothing is returned without a calibration.

CLI (run at the robot, arm standing at P1 or P3):
    python -m pavebot.vision.adapter pick show            # list detections, save preview png
    python -m pavebot.vision.adapter pick ref [--index k]
    python -m pavebot.vision.adapter pick calx [--index k]
    python -m pavebot.vision.adapter pick caly [--index k]
    python -m pavebot.vision.adapter pick test            # offsets for every stone, nothing sent
    python -m pavebot.vision.adapter place ref|calx|caly|test
  add --file x.npz (saved frame) or --demo (synthetic scene) to work without the camera.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))   # team files import each other flat
import luecken as lk            # noqa: E402
import stein_erkennung as se    # noqa: E402
import stone_fit as sf          # noqa: E402

from .. import config as C                                  # noqa: E402
from ..protocol import LimitError, check_caps, norm_yaw     # noqa: E402


class VisionError(RuntimeError):
    pass


# ---------------------------------------------------------------- sources
def open_source(file: str | None = None, demo: bool = False):
    """Same sources as the team's script: camera, saved .npz or synthetic demo."""
    if demo:
        return se.DemoQuelle()
    if file:
        return se.DateiQuelle(file)
    return se.KameraQuelle(C.CAMERA_IP, C.CAMERA_PORT)


def grab(source, tries: int = 3):
    for _ in range(tries):
        frame = source.hole_bild()
        if frame is not None:
            return frame
    raise VisionError("no frame from the camera (port in RUN? Vision Assistant live view closed?)")


def save_frame(path: Path, frame) -> None:
    xyz, amp, gueltig = frame
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, xyz=xyz, amp=amp, gueltig=gueltig)


# ---------------------------------------------------------------- geometry helpers
def plane_basis(n: np.ndarray):
    n = n / np.linalg.norm(n)
    t = np.array([1.0, 0.0, 0.0]) if abs(n[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = np.cross(n, t)
    u /= np.linalg.norm(u)
    v = np.cross(n, u)                     # u x v = n  (right-handed seen from the camera side)
    return u, v


def ang2(vec) -> float:
    return math.degrees(math.atan2(vec[1], vec[0]))


@dataclass
class Detection:
    index: int
    point: np.ndarray      # stone top centre, camera frame (m)
    axis: np.ndarray       # long axis, camera frame (unit)
    normal: np.ndarray     # top-face normal, camera frame (unit, towards camera)
    info: dict = field(default_factory=dict)


def detect_stones(frame, rng=None, ohne_boden: bool = C.VISION_OHNE_BODEN, only_valid: bool = True,
                  ignore: np.ndarray | None = None):
    """VISION_METHOD 'fit' (default): known-size rectangle fit, works on packed pallets.
    'team': the team's erkenne_steine. Returns (detections, raw results for drawing)."""
    rng = rng or np.random.default_rng(1)
    xyz, amp, gueltig = frame
    if ignore is not None:
        gueltig = gueltig & ~ignore              # rover body / other fixed clutter at this photo pose
    if getattr(C, "VISION_METHOD", "fit") == "fit":
        stones, _ = sf.find_stones(xyz, gueltig, rng)
        dets = [Detection(i, s["point"], s["axis"], s["normal"], dict(s["info"]))
                for i, s in enumerate(stones)]
        return dets, stones
    funde, _, _ = se.erkenne_steine(xyz, gueltig, rng, amp, ohne_boden)
    dets = []
    for i, f in enumerate(funde):
        if only_valid and (not f["stein"] or f["am_rand"]):
            continue
        dets.append(Detection(i, np.array(f["greifpunkt_m"], float), np.array(f["_achse"], float),
                              np.array(f["_normale"], float),
                              {k: v for k, v in f.items() if not k.startswith("_")}))
    return dets, funde


def detect_gaps(frame, rng=None):
    """Runs the team's finde_luecken. Returns list of Detection (point = top of the finished stone)."""
    rng = rng or np.random.default_rng(1)
    xyz, _, gueltig = frame
    luecken, info = lk.finde_luecken(xyz, gueltig, C.STONE_L_MM / 1000.0, C.STONE_W_MM / 1000.0, rng)
    dets = []
    for i, g in enumerate(luecken):
        n = info["n"] if info and "n" in info else np.array([0.0, 0.0, 1.0])
        dets.append(Detection(i, np.array(g["ablagepunkt_m"], float), np.array(g["_achse"], float),
                              np.array(n, float), {k: v for k, v in g.items() if not k.startswith("_")}))
    return dets, luecken, info


# ---------------------------------------------------------------- calibration
class CamCalib:
    """REF + CAL for one photo pose. Stored as JSON in calib/."""

    def __init__(self, d: dict):
        self.d = d
        self.c0 = np.array(d["c0"], float)
        self.a0 = np.array(d["a0"], float)
        self.n0 = np.array(d["n0"], float)
        self.u = np.array(d["u"], float)
        self.v = np.array(d["v"], float)
        self.M = np.array(d["M"], float) if d.get("M") is not None else None

    @property
    def complete(self) -> bool:
        return self.M is not None

    @classmethod
    def load(cls, path: Path) -> "CamCalib":
        try:
            return cls(json.loads(Path(path).read_text()))
        except FileNotFoundError as e:
            raise VisionError(f"no calibration {path}: run ref / calx / caly first") from e

    def save(self, path: Path) -> None:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        Path(path).write_text(json.dumps(self.d, indent=2))

    # --- maths
    def plane2(self, p) -> np.ndarray:
        q = (np.asarray(p, float) - self.c0) * 1000.0
        return np.array([q @ self.u, q @ self.v])

    def height(self, p) -> float:
        return float((np.asarray(p, float) - self.c0) @ self.n0 * 1000.0)

    def axis2(self, a) -> np.ndarray:
        a = np.asarray(a, float)
        return np.array([a @ self.u, a @ self.v])

    def to_offsets(self, point, axis):
        """-> dx, dy, dz (mm, base frame) and yaw in the BASE frame (deg, -90..90]."""
        if not self.complete:
            raise VisionError("calibration incomplete (calx / caly missing)")
        # Plane mm -> base mm is physically a pure ROTATION (both in mm, rigid camera mount).
        # Use only the rotation part of the fitted M (polar decomposition): the jog noise in M
        # would otherwise scale positions by a few % and skew angles (tested: 5.7 -> 3.9 mm, 5 -> 3 deg).
        Rm = self.rotation
        dx, dy = Rm @ self.plane2(point)
        dz = self.height(point)
        yaw_base = norm_yaw(ang2(Rm @ self.axis2(axis)) - ang2(Rm @ self.axis2(self.a0)))
        return float(dx), float(dy), float(dz), float(yaw_base)

    @property
    def rotation(self) -> np.ndarray:
        U, _, Vt = np.linalg.svd(self.M)
        return U @ Vt

    # --- building it
    @classmethod
    def from_ref(cls, det: Detection, pose: str) -> "CamCalib":
        n0 = det.normal / np.linalg.norm(det.normal)
        u, v = plane_basis(n0)
        return cls({"pose": pose, "created": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "c0": det.point.tolist(), "a0": det.axis.tolist(), "n0": n0.tolist(),
                    "u": u.tolist(), "v": v.tolist(), "M": None, "calx": None, "caly": None})

    def add_cal(self, which: str, det: Detection, jog_mm: float) -> list[str]:
        self.d[which] = {"point": det.point.tolist(), "jog_mm": jog_mm}
        notes = []
        h = self.height(det.point)
        if abs(h) > 5:
            notes.append(f"{which}: stone height changed by {h:.1f} mm during a horizontal jog "
                         "(Linear jog? same stone?)")
        # the REF stone must appear to have moved by about the jog distance (pure rotation map:
        # a plane shift of 30 mm is 30 mm in base). Far off -> wrong stone picked, or wrong jog.
        shift = float(np.linalg.norm(self.plane2(det.point)))
        if not (0.6 * jog_mm <= shift <= 1.4 * jog_mm):
            notes.append(f"{which}: REF stone appears shifted by {shift:.0f} mm, jog was {jog_mm:.0f} mm "
                         "(other stone matched? jogged in Tool instead of Base? wrong --jog?)")
        if self.d.get("calx") and self.d.get("caly"):
            dX = self.plane2(self.d["calx"]["point"])
            dY = self.plane2(self.d["caly"]["point"])
            D = np.column_stack([dX, dY])
            if abs(np.linalg.det(D)) < 1e-6:
                raise VisionError("calx and caly shifts are parallel: did the robot really jog X then Y?")
            jx, jy = self.d["calx"]["jog_mm"], self.d["caly"]["jog_mm"]
            # robot moves +jog along base X -> the stone appears to move -jog along base X
            B = np.array([[-jx, 0.0], [0.0, -jy]])
            M = B @ np.linalg.inv(D)
            sv = np.linalg.svd(M, compute_uv=False)
            det_m = float(np.linalg.det(M))
            self.d["M"] = M.tolist()
            self.d["check"] = {"singular_values": sv.round(3).tolist(), "det": round(det_m, 3)}
            self.M = M
            if not (0.9 < sv.min() and sv.max() < 1.1):
                notes.append(f"scale looks wrong (singular values {sv.round(3)}, expect ~1.0)")
            if det_m < 0:
                notes.append("det(M) < 0: mirrored mapping, check the jog directions (+X, then +Y)")
        return notes


def _pick_detection(dets, index, near=None, what="stone"):
    if index is not None:
        for d in dets:
            if d.index == index:
                return d
        raise VisionError(f"no valid {what} with index {index} (see the preview image)")
    if not dets:
        raise VisionError(f"no valid {what} found")
    if near is None:
        if len(dets) != 1:
            raise VisionError(f"{len(dets)} {what}s visible: pass --index k (see the preview image)")
        return dets[0]
    dist = sorted((float(np.linalg.norm(d.point - near)), i) for i, d in enumerate(dets))
    if len(dist) > 1 and dist[1][0] < 1.4 * dist[0][0]:
        raise VisionError("two stones are about equally close to the REF position: pass --index k")
    return dets[dist[0][1]]


# ---------------------------------------------------------------- ignore mask
def ignore_file(calib_file: Path) -> Path:
    return Path(calib_file).with_name(Path(calib_file).stem + "_ignore.json")


def load_ignore(calib_file: Path, shape) -> np.ndarray | None:
    """Pixel boxes [x0, y0, x1, y1] that are never stones at this photo pose (the camera is on the
    arm, so at P1 / P3 the rover's own wheels and chassis sit at fixed pixels). None if no file."""
    f = ignore_file(calib_file)
    if not f.exists():
        return None
    m = np.zeros(shape, bool)
    for x0, y0, x1, y1 in json.loads(f.read_text()).get("rects", []):
        m[max(y0, 0):y1, max(x0, 0):x1] = True
    return m


def add_ignore(calib_file: Path, rect) -> Path:
    f = ignore_file(calib_file)
    d = json.loads(f.read_text()) if f.exists() else {"rects": []}
    d["rects"].append([int(v) for v in rect])
    f.parent.mkdir(parents=True, exist_ok=True)
    f.write_text(json.dumps(d, indent=2))
    return f


# ---------------------------------------------------------------- pick
def blocked_above(frame, det, margin_mm: float | None = None, rise_mm: float = 25.0, min_px: int = 8) -> str:
    """'' if the gripper can come straight down on this stone, else the reason.
    Blocked = any camera points higher than the stone's top by > rise_mm inside the stone
    footprint grown by margin_mm (higher neighbours = the stone sits in a pit)."""
    margin = (getattr(C, "PICK_CLEAR_MARGIN_MM", 40.0) if margin_mm is None else margin_mm) / 1000.0
    xyz, _, g = frame
    ok = g & np.isfinite(xyz).all(-1) & (np.linalg.norm(xyz, axis=-1) > 0.05)
    p = xyz[ok] - det.point
    n = det.normal / np.linalg.norm(det.normal)
    a = det.axis - np.dot(det.axis, n) * n
    a /= np.linalg.norm(a)
    b = np.cross(n, a)
    la, lb, up = p @ a, p @ b, p @ n
    box = (np.abs(la) < sf.STONE_L / 2 + margin) & (np.abs(lb) < sf.STONE_W / 2 + margin)
    high = box & (up > rise_mm / 1000.0) & (up < 0.6)
    k = int(high.sum())
    if k >= min_px:
        return f"blocked: {k} points up to {up[high].max() * 1000:.0f} mm higher within {margin * 1000:.0f} mm"
    return ""


@dataclass
class PickResult:
    dx: float
    dy: float
    dz: float
    yaw: float              # RAPID yaw (about the flange axis)
    yaw_base: float
    index: int
    candidates: list        # every stone seen, with offsets / reason


class PickVision:
    def __init__(self, calib_file: Path = C.PICK_CALIB_FILE):
        self.calib = CamCalib.load(calib_file)
        if not self.calib.complete:
            raise VisionError(f"{calib_file}: calibration incomplete (calx / caly missing)")
        self.calib_file = calib_file
        self.rng = np.random.default_rng(1)

    def find_pick(self, frame) -> PickResult | None:
        dets, _ = detect_stones(frame, self.rng, ignore=load_ignore(self.calib_file, frame[2].shape))
        cands = []
        for d in dets:
            dx, dy, dz, yb = self.calib.to_offsets(d.point, d.axis)
            yaw = norm_yaw(C.PICK_YAW_SIGN * yb)
            dz_seen = dz
            if not getattr(C, "PICK_USE_DZ", True):
                dz = 0.0     # stones sit on the same surface as REF: go to the taught height, always
            c = {"index": d.index, "dx": round(dx, 1), "dy": round(dy, 1), "dz": round(dz, 1),
                 "yaw": round(yaw, 1), "ok": True, "reason": ""}
            c["dz_seen"] = round(dz_seen, 1)
            try:
                check_caps("PICK", dx, dy, dz_seen, yaw)      # wrong-height stones are still refused
            except LimitError as e:
                c["ok"], c["reason"] = False, str(e)
            r = math.hypot(dx, dy)
            if c["ok"] and getattr(C, "PICK_MODE", "ref") == "any":
                blk = blocked_above(frame, d)
                if blk:
                    c["ok"], c["reason"] = False, blk
            elif c["ok"] and r > getattr(C, "PICK_MAX_RADIAL_MM", 35.0):
                # packed pallet: a neighbour is >= ~100 mm from the REF stone. Anything this far
                # out is a neighbour (target missed), not the stone at the pick spot.
                c["ok"], c["reason"] = False, f"{r:.0f} mm from REF > PICK_MAX_RADIAL_MM (neighbour?)"
            cands.append(c)
        ok = [c for c in cands if c["ok"]]
        if not ok:
            return None
        top = max(c["dz"] for c in ok)                       # highest layer first ...
        layer = [c for c in ok if c["dz"] > top - 15.0]
        best = min(layer, key=lambda c: math.hypot(c["dx"], c["dy"]))   # ... then nearest REF
        yb = C.PICK_YAW_SIGN * best["yaw"]
        return PickResult(best["dx"], best["dy"], best["dz"], best["yaw"], yb, best["index"], cands)


# ---------------------------------------------------------------- place
@dataclass
class PlaceCorrection:
    dx: float
    dy: float
    dz: float
    yaw: float
    moved_mm: float
    turned_deg: float
    index: int


class PlaceVision:
    """Plan decides WHERE, vision only corrects by a few mm / degrees (snaps to a detected L-corner)."""

    def __init__(self, calib_file: Path = C.PLACE_CALIB_FILE):
        self.calib = CamCalib.load(calib_file)
        if not self.calib.complete:
            raise VisionError(f"{calib_file}: calibration incomplete (calx / caly missing)")
        self.rng = np.random.default_rng(1)

    def correct(self, frame, target) -> PlaceCorrection | None:
        dets, _, info = detect_gaps(frame, self.rng)
        best = None
        for d in dets:
            dx, dy, _, yb = self.calib.to_offsets(d.point, d.axis)
            yaw = norm_yaw(C.PLACE_YAW_SIGN * yb)
            moved = math.hypot(dx - target.dx, dy - target.dy)
            turned = abs(norm_yaw(yaw - target.yaw))
            if moved <= C.PLACE_SNAP_MM and turned <= C.PLACE_SNAP_DEG:
                if best is None or moved < best.moved_mm:
                    best = PlaceCorrection(round(dx, 1), round(dy, 1), target.dz, round(yaw, 1),
                                           round(moved, 1), round(turned, 1), d.index)
        return best


# ---------------------------------------------------------------- CLI
def _preview(frame, funde, path: Path, gaps=None, info=None, ignore=None):
    import cv2
    xyz, amp, _ = frame
    if gaps is not None:
        img = lk.zeichne_luecken(amp, gaps, info)
    elif funde and "inside_px" in funde[0]:
        img = sf.draw(amp, funde)
    else:
        img = se.zeichne(amp, funde)
    if ignore is not None and ignore.any():                 # hatch the ignored boxes in the preview
        k = img.shape[0] // ignore.shape[0]
        m = cv2.resize(ignore.astype(np.uint8), (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST) > 0
        img[m] = (0.5 * img[m] + 0.5 * np.array([0, 0, 255])).astype(np.uint8)
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), img)
    return path


def main(argv=None):
    ap = argparse.ArgumentParser(description="Vision adapter: calibration and offline checks")
    ap.add_argument("side", choices=["pick", "place"])
    ap.add_argument("step", choices=["show", "ref", "calx", "caly", "test", "ignore"])
    ap.add_argument("--index", type=int, default=None, help="detection index from the preview image")
    ap.add_argument("--rect", nargs=4, type=int, metavar=("X0", "Y0", "X1", "Y1"),
                    help="ignore: pixel box (camera pixels, 224 x 172; preview is 3x) that is never a stone "
                         "at this photo pose, e.g. the rover's wheels. Repeat the command for more boxes.")
    ap.add_argument("--jog", type=float, default=30.0,
                    help="mm jogged for calx / caly. Keep < half a stone width (packed pallet: neighbours are ~100 mm away)")
    ap.add_argument("--file", help="saved frame (.npz) instead of the camera")
    ap.add_argument("--demo", action="store_true", help="synthetic scene instead of the camera")
    ap.add_argument("--save", action="store_true", help="also save the frame to data/vision/")
    a = ap.parse_args(argv)

    calib_file = C.PICK_CALIB_FILE if a.side == "pick" else C.PLACE_CALIB_FILE
    pose = "P1 (HoverPick)" if a.side == "pick" else "P3 (HoverPlace)"
    if a.step == "ignore":
        if not a.rect:
            raise SystemExit("ignore needs --rect X0 Y0 X1 Y1 (camera pixels)")
        f = add_ignore(calib_file, a.rect)
        print(f"ignore box {a.rect} added -> {f}. Run 'show' again to check.")
        return
    src = open_source(a.file, a.demo)
    try:
        frame = grab(src)
    finally:
        src.stop()
    stamp = time.strftime("%H%M%S")
    if a.save:
        p = C.DATA_DIR / "vision" / f"{a.side}_{a.step}_{stamp}.npz"
        save_frame(p, frame)
        print("frame saved:", p)

    ign = load_ignore(calib_file, frame[2].shape)
    dets, funde = detect_stones(frame, ignore=ign)
    prev = _preview(frame, funde, C.DATA_DIR / "vision" / f"{a.side}_{a.step}_{stamp}.png", ignore=ign)
    print(f"{len(dets)} valid stone(s) (full stones, not cut by the image edge). Preview: {prev}")
    for d in dets:
        print(f"  index {d.index}: centre {np.round(d.point, 3).tolist()} m, "
              f"{d.info.get('laenge_m')} x {d.info.get('breite_m')} m, height {d.info.get('hoehe_m')} m"
              + (f", score {d.info['score']}" if "score" in d.info else ""))

    if a.step == "show":
        return
    if a.step == "ref":
        det = _pick_detection(dets, a.index)
        cal = CamCalib.from_ref(det, pose)
        cal.save(calib_file)
        print(f"REF saved ({pose}) -> {calib_file}. Next: jog +{a.jog:.0f} mm base X, then 'calx'.")
        return
    if a.step in ("calx", "caly"):
        cal = CamCalib.load(calib_file)
        det = _pick_detection(dets, a.index, near=cal.c0)
        notes = cal.add_cal(a.step, det, a.jog)
        cal.save(calib_file)
        for n in notes:
            print("WARNING:", n)
        if cal.complete:
            print(f"Calibration complete -> {calib_file}  check: {cal.d['check']}")
            print("Move the robot back to the photo pose (MoveAbsJ / PP to HoverPick or HoverPlace).")
        else:
            print(f"{a.step} saved. Next: back, jog +{a.jog:.0f} mm base Y, then 'caly'.")
        return
    if a.step == "test":
        if a.side == "pick":
            res = PickVision(calib_file).find_pick(frame)
            if res is None:
                print("NONE: no stone within the pick caps")
            else:
                for c in res.candidates:
                    print("  ", c)
                print(f"-> PICK;{res.dx:.1f};{res.dy:.1f};{res.dz:.1f};{res.yaw:.1f}  (index {res.index})")
        else:
            cal = CamCalib.load(calib_file)
            gdets, _, _ = detect_gaps(frame)
            for d in gdets:
                dx, dy, dz, yb = cal.to_offsets(d.point, d.axis)
                print(f"  gap {d.index}: PLACE;{dx:.1f};{dy:.1f};0.0;{norm_yaw(C.PLACE_YAW_SIGN * yb):.1f}"
                      f"  (liegt_an {d.info.get('liegt_an')})")


if __name__ == "__main__":
    try:
        main()
    except VisionError as e:
        raise SystemExit(f"VISION: {e}")
