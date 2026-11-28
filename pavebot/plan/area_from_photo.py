"""
Area from a photo: hand-drawn outline (pen on paper, JPEG/PNG) -> 0/1 matrix for LayoutPattern.

This is the "AI tool" slot in LayoutPattern.py ("insert Matrix A here, if you modelled it by
our AI Tool"). The output matrix has the same meaning as LayoutPattern's own A:
    0 = outside the laying area (also the mandatory 0 border, and excluded sections)
    1 = free cell inside the area, to be filled with stones (ids >= 2 are given by LayoutPattern)
One cell = CELL_MM (half a stone + half a joint, config.py), so a 20-cell-wide area is ~2 m.

What the photo may contain (see tests/test_area.py for a synthetic one):
  - ONE closed outline in pen, any number of sides, on plain or grid paper
  - closed loops INSIDE the outline = excluded sections (drain cover, tree pit ...) -> 0
  - dimension lines, numbers, grid lines: ignored (they do not enclose anything)
Small gaps in the stroke are bridged automatically.

    python -m pavebot.plan.area_from_photo photo.jpg --cells 20 12            # 20 x 12 cells, prints matrix
    python -m pavebot.plan.area_from_photo photo.jpg --cells 20 12 --out data/area.json
    python -m pavebot.plan.plan_io --area data/area.json                      # pattern + targets from it
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np


class AreaError(RuntimeError):
    pass


# ---------------------------------------------------------------- ink
def ink_mask(img: np.ndarray, ink: str = "auto") -> np.ndarray:
    """255 where the pen is. Ignores paper, shadows and the thin grey grid of squared paper."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    _, s, v = cv2.split(hsv)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    saturated = (s > 60) & (v > 40)
    if ink == "auto":
        ink = "color" if saturated.mean() > 0.0005 else "dark"
    if ink == "color":                                    # blue / red / green pen
        mask = saturated.astype(np.uint8) * 255
    else:                                                 # black ink or pencil
        bg = cv2.medianBlur(gray, 51)                     # local paper brightness (handles shadows)
        diff = cv2.subtract(bg, gray)
        paper = np.median(gray)
        mask = ((diff > 45) | (gray < 0.5 * paper)).astype(np.uint8) * 255
    k = max(3, min(img.shape[:2]) // 300)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    return mask


def _largest_enclosed(mask: np.ndarray):
    """Largest background region that does not touch the image border, or None."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats(cv2.bitwise_not(mask), connectivity=4)
    H, W = mask.shape
    best, best_area = None, 0
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if x == 0 or y == 0 or x + w == W or y + h == H:
            continue
        if area > best_area:
            best, best_area = i, area
    return None if best is None else (labels == best).astype(np.uint8) * 255


# ---------------------------------------------------------------- shape
def area_masks(img: np.ndarray, ink: str = "auto"):
    """-> (inside, holes) as 255-masks at photo resolution. inside already excludes the holes."""
    base = ink_mask(img, ink)
    H, W = base.shape
    min_area = 0.01 * H * W                               # the area covers >= 1 % of the photo

    region = None
    # solid filled shape?
    n, labels, stats, _ = cv2.connectedComponentsWithStats(base)
    if n > 1:
        big = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        x, y, w, h, area = stats[big]
        if area >= min_area and area > 0.5 * w * h:
            region = (labels == big).astype(np.uint8) * 255
    # outline: thicken the stroke step by step until the interior is sealed, then grow the
    # interior back. While a gap is still open, the largest sealed region may be an inner loop
    # (excluded section) or a digit; once the outline seals, the region is by far the largest of
    # all steps -> take the thinnest step that reaches most of that maximum.
    if region is None:
        found = []                                        # (kernel, region, area) per step
        for g in [1] + [max(3, int(min(H, W) * f)) for f in (0.005, 0.01, 0.02, 0.03, 0.05, 0.08)]:
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (g, g))
            cand = _largest_enclosed(cv2.dilate(base, kernel) if g > 1 else base)
            found.append((kernel, cand, 0 if cand is None else cv2.countNonZero(cand)))
        amax = max(a for _, _, a in found)
        if amax >= min_area:
            for kernel, cand, area in found:
                if area >= 0.7 * amax:
                    region = cv2.dilate(cand, kernel) if kernel.shape[0] > 1 else cand
                    break
    if region is None:
        raise AreaError("no closed outline found in the photo (gap too large? close it with the pen)")

    stroke = max(1, min(H, W) // 400)
    region = cv2.dilate(region, np.ones((stroke, stroke), np.uint8))

    # excluded sections = enclosed loops inside the outline
    cnts, _ = cv2.findContours(region, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    outer = np.zeros_like(region)
    cv2.drawContours(outer, [max(cnts, key=cv2.contourArea)], -1, 255, cv2.FILLED)
    holes = cv2.bitwise_and(outer, cv2.bitwise_not(region))
    holes = cv2.bitwise_and(holes, cv2.bitwise_not(base))
    nh, hl, hs, _ = cv2.connectedComponentsWithStats(holes)
    keep = np.zeros_like(holes)
    for i in range(1, nh):
        if hs[i, cv2.CC_STAT_AREA] >= 0.1 * min_area:
            keep[hl == i] = 255
    keep = cv2.dilate(keep, np.ones((stroke, stroke), np.uint8))
    inside = cv2.bitwise_and(outer, cv2.bitwise_not(keep))
    return inside, keep


def to_matrix(inside: np.ndarray, cells_x: int, cells_y: int, keep_aspect: bool = True,
              border: int = 1, fill: float = 0.5) -> np.ndarray:
    """Scale the inside-mask to at most cells_x * cells_y cells and pad with a 0 border
    (LayoutPattern needs one). A cell is 1 when at least `fill` of it is inside the area."""
    x, y, w, h = cv2.boundingRect(inside)
    crop = inside[y:y + h, x:x + w]
    if keep_aspect:
        s = min(cells_x / w, cells_y / h)
        cx, cy = max(1, round(w * s)), max(1, round(h * s))
    else:
        cx, cy = cells_x, cells_y
    cover = cv2.resize(crop, (cx, cy), interpolation=cv2.INTER_AREA) / 255.0
    cells = (cover >= fill).astype(int)
    return np.pad(cells, border, constant_values=0)


def area_from_photo(image_path, cells_x: int, cells_y: int, keep_aspect: bool = True,
                    ink: str = "auto", debug_dir: Path | None = None) -> np.ndarray:
    img = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    if img is None:
        raise AreaError(f"cannot read image {image_path}")
    inside, holes = area_masks(img, ink)
    if debug_dir:
        debug_dir = Path(debug_dir)
        debug_dir.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(debug_dir / "area_inside.png"), inside)
        cv2.imwrite(str(debug_dir / "area_holes.png"), holes)
    return to_matrix(inside, cells_x, cells_y, keep_aspect)


def print_matrix(A: np.ndarray) -> None:
    for row in A:
        print("".join(str(int(v)) for v in row))


def main(argv=None):
    ap = argparse.ArgumentParser(description="Hand-drawn outline photo -> 0/1 area matrix for LayoutPattern")
    ap.add_argument("image", help="JPEG / PNG of the drawn outline")
    ap.add_argument("--cells", nargs=2, type=int, required=True, metavar=("X", "Y"),
                    help="max cells across and down (1 cell = CELL_MM, half a stone)")
    ap.add_argument("--stretch", action="store_true", help="use exactly X x Y cells (ignore aspect)")
    ap.add_argument("--ink", choices=["auto", "color", "dark"], default="auto")
    ap.add_argument("--out", type=Path, help="write the matrix as JSON (for plan_io --area)")
    ap.add_argument("--debug", type=Path, metavar="DIR", help="write area_inside.png / area_holes.png")
    a = ap.parse_args(argv)
    A = area_from_photo(a.image, a.cells[0], a.cells[1], not a.stretch, a.ink, a.debug)
    print(f"{A.shape[0]} rows x {A.shape[1]} cols incl. 0 border, {int(A.sum())} free cells")
    print_matrix(A)
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(A.tolist()))
        print(f"-> {a.out}   (next: python -m pavebot.plan.plan_io --area {a.out})")


if __name__ == "__main__":
    try:
        main()
    except AreaError as e:
        raise SystemExit(f"AREA: {e}")
