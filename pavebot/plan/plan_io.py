"""
Plan adapter: turns the team's pattern (LayoutPattern.py, unchanged) into robot place targets.

Why an adapter: LayoutPattern's X / Y / R arrays are not usable as they are
  - X, Y point at ONE of the two cells (a different one per branch), not the stone centre
  - R set inside each case is overwritten after the case; the start stone's R is never set
  - x = (n-1-col) grows to the LEFT, y grows UP -> a mirrored (left-handed) frame
So this module ignores X / Y / R and reads only the final matrix A
(cell value k >= 2 = stone k, ids in laying order). From the two cells of each stone:
  centre = mean of the two cell centres, yaw = 0 deg if both cells are in one row, else 90 deg.

Plan frame (right-handed, as the matrix is printed): x = column * CELL_MM to the right,
y = (n-1-row) * CELL_MM upwards. Stone 1 of the plan (lowest id) is laid at the TAUGHT
place contact, so every target is an offset relative to it, rotated into the base frame by
theta = (base angle of stone 1's long axis) - (plan yaw of stone 1)   [calib/plan_frame.json].

    python -m pavebot.plan.plan_io                         # run LayoutPattern, write data/plan.json + png
    python -m pavebot.plan.plan_io --area data/area.json   # 0/1 area (area_from_photo) -> LayoutPattern fills it
    python -m pavebot.plan.plan_io --matrix my_matrix.json # a matrix that already has stone ids
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import math
import runpy
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from .. import config as C
from ..protocol import norm_yaw


@dataclass
class PlanStone:
    id: int
    cells: list            # [(row, col), (row, col)]
    x_mm: float            # centre, plan frame
    y_mm: float
    yaw_deg: float         # 0 = long axis along plan x, 90 = along plan y


@dataclass
class PlaceTarget:
    seq: int               # laying order 0, 1, 2, ...
    id: int                # stone id from the pattern
    dx: float              # offsets relative to the taught place contact (base frame, mm / deg)
    dy: float
    dz: float
    yaw: float
    plan_x: float          # for plots / dataset
    plan_y: float
    plan_yaw: float


# ---------------------------------------------------------------- reading the pattern
def run_layout_pattern(path: Path = C.LAYOUT_PATTERN_FILE) -> np.ndarray:
    """Runs the team's script unchanged and returns its final matrix A."""
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        g = runpy.run_path(str(path), run_name="layout_pattern")
    return np.array(g["A"], dtype=int)


# The three places in LayoutPattern.py that hard-code its own test area. They are swapped
# at run time (the file on disk stays untouched); if the team edits them, we fail loudly.
_LP_AREA = """A = [
    [
        0 if zeile in (0, n - 1) or spalte in (0, n - 1) else 1
        for spalte in range(n)
    ]
    for zeile in range(n)
]"""
_LP_START = "A[n-2][n-2] = k\nA[n-3][n-2] = k"
_LP_CUTOUT = "for r in range(10):\n    for e in range(r):\n        A[10-r][e]=0"


def start_cells(area: np.ndarray) -> tuple[int, int]:
    """LayoutPattern starts with a vertical stone at the bottom-right of the area. For a drawn
    area: the lowest row with a free cell that has a free cell above it, rightmost column."""
    rows, cols = np.nonzero((area[1:] == 1) & (area[:-1] == 1))
    if len(rows) == 0:
        raise SystemExit("area has no two vertically adjacent free cells: not even one stone fits")
    r = rows.max()
    c = cols[rows == r].max()
    return int(r + 1), int(c)              # lower cell of the pair


def run_layout_pattern_on_area(area: np.ndarray, path: Path = C.LAYOUT_PATTERN_FILE) -> np.ndarray:
    """Runs the team's script with OUR 0/1 area instead of its built-in 25x25 test area.
    The area is padded to a square with 0 (LayoutPattern uses one n for both directions)."""
    area = np.asarray(area, dtype=int)
    if area.ndim != 2 or not set(np.unique(area)) <= {0, 1}:
        raise SystemExit("area must be a 2-D 0/1 matrix (use area_from_photo or a 0/1 json)")
    n = max(area.shape)
    sq = np.zeros((n, n), dtype=int)
    sq[:area.shape[0], :area.shape[1]] = area
    if sq[0].any() or sq[-1].any() or sq[:, 0].any() or sq[:, -1].any():
        sq = np.pad(sq, 1, constant_values=0)          # LayoutPattern needs a 0 border
        n += 1
    r0, c0 = start_cells(sq)

    src = Path(path).read_text(encoding="utf-8")
    for old in (_LP_AREA, _LP_START, _LP_CUTOUT, "\nn = 25\n"):
        if old not in src:
            raise SystemExit(f"{path.name} changed: cannot inject the area any more "
                             f"(paste the matrix at 'insert Matrix A here' by hand)")
    src = (src.replace("\nn = 25\n", f"\nn = {n}\n", 1)
              .replace(_LP_AREA, f"A = {json.dumps(sq.tolist())}", 1)
              .replace(_LP_START, f"A[{r0}][{c0}] = k\nA[{r0 - 1}][{c0}] = k", 1)
              .replace(_LP_CUTOUT, "pass", 1))
    g: dict = {"__name__": "layout_pattern"}
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        exec(compile(src, str(path), "exec"), g)       # noqa: S102 - the team's own script
    return np.array(g["A"], dtype=int)


def load_matrix(path: Path) -> np.ndarray:
    path = Path(path)
    if path.suffix == ".json":
        return np.array(json.loads(path.read_text()), dtype=int)
    if path.suffix == ".npy":
        return np.load(path).astype(int)
    return np.loadtxt(path, delimiter=None if path.suffix != ".csv" else ",", dtype=int)


def stones_from_matrix(A: np.ndarray, cell_mm: float = C.CELL_MM) -> tuple[list[PlanStone], list[str]]:
    """Every value k >= 2 must occupy exactly two neighbouring cells."""
    A = np.asarray(A, dtype=int)
    n_rows = A.shape[0]
    stones, problems = [], []
    for k in sorted(int(v) for v in np.unique(A) if v >= 2):
        rc = [tuple(int(i) for i in p) for p in np.argwhere(A == k)]
        if len(rc) != 2:
            problems.append(f"stone {k}: {len(rc)} cells {rc} (expected 2)")
            continue
        (r1, c1), (r2, c2) = rc
        if abs(r1 - r2) + abs(c1 - c2) != 1:
            problems.append(f"stone {k}: cells {rc} are not neighbours")
            continue
        xs = [c * cell_mm for c in (c1, c2)]
        ys = [(n_rows - 1 - r) * cell_mm for r in (r1, r2)]
        yaw = 0.0 if r1 == r2 else 90.0
        stones.append(PlanStone(k, rc, float(np.mean(xs)), float(np.mean(ys)), yaw))
    holes = int(np.sum(A == 1))
    if holes:
        problems.append(f"{holes} interior cell(s) still 1 (no stone fits -> half stone / cut)")
    return stones, problems


# ---------------------------------------------------------------- plan frame -> robot offsets
def load_theta(stone1: PlanStone, path: Path = C.PLAN_FRAME_FILE) -> tuple[float, bool]:
    """theta = rotation of the plan frame into the base frame (deg). Returns (theta, calibrated)."""
    try:
        d = json.loads(Path(path).read_text())
        return float(d["stone1_axis_deg_base"]) - stone1.yaw_deg, True
    except (FileNotFoundError, KeyError, json.JSONDecodeError):
        return 0.0, False


def to_place_targets(stones: list[PlanStone], theta_deg: float,
                     yaw_sign: int = C.PLACE_YAW_SIGN) -> list[PlaceTarget]:
    s1 = stones[0]
    t = math.radians(theta_deg)
    ct, st = math.cos(t), math.sin(t)
    out = []
    for i, s in enumerate(stones):
        px, py = s.x_mm - s1.x_mm, s.y_mm - s1.y_mm
        dx, dy = ct * px - st * py, st * px + ct * py
        yaw = yaw_sign * norm_yaw(s.yaw_deg - s1.yaw_deg)
        out.append(PlaceTarget(i, s.id, round(dx, 1), round(dy, 1), 0.0, round(norm_yaw(yaw), 1),
                               round(s.x_mm, 1), round(s.y_mm, 1), s.yaw_deg))
    return out


def crop(targets: list[PlaceTarget], max_offs: float = C.PLACE_MAX_OFFS_MM,
         max_yaw: float = C.PLACE_MAX_YAW_DEG, max_stones: int | None = None,
         prefix: bool = True):
    """Keeps the plan ORDER and drops stones the arm cannot reach (Husky is not used).
    prefix=True (default): stop at the first unreachable stone, so every laid stone has its
    planned neighbours. prefix=False: keep every reachable stone (can leave holes)."""
    kept, dropped = [], []
    stopped = False
    for tg in targets:
        reach = abs(tg.dx) <= max_offs and abs(tg.dy) <= max_offs and abs(tg.yaw) <= max_yaw
        if reach and not stopped:
            kept.append(tg)
        else:
            dropped.append(tg)
            if prefix:
                stopped = True
    if max_stones is not None:
        dropped = kept[max_stones:] + dropped
        kept = kept[:max_stones]
    return kept, dropped


# ---------------------------------------------------------------- files
def save_plan(path: Path, targets: list[PlaceTarget], meta: dict) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"meta": meta, "targets": [asdict(t) for t in targets]}, indent=2))


def load_plan(path: Path) -> list[PlaceTarget]:
    d = json.loads(Path(path).read_text())
    return [PlaceTarget(**t) for t in d["targets"]]


def plot_plan(path: Path, stones: list[PlanStone], kept_ids: set, title: str = "") -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    fig, ax = plt.subplots(figsize=(9, 9))
    L, W = C.STONE_L_MM, C.STONE_W_MM
    for s in stones:
        w, h = (L, W) if s.yaw_deg == 0 else (W, L)
        keep = s.id in kept_ids
        ax.add_patch(Rectangle((s.x_mm - w / 2, s.y_mm - h / 2), w, h,
                               facecolor="#9ec5e8" if keep else "#eeeeee",
                               edgecolor="#1f4e79" if keep else "#aaaaaa", lw=1))
        ax.text(s.x_mm, s.y_mm, str(s.id), ha="center", va="center", fontsize=6,
                color="black" if keep else "#999999")
    s1 = stones[0]
    ax.plot(s1.x_mm, s1.y_mm, "r*", ms=14, label="stone 1 = taught place contact")
    ax.set_aspect("equal")
    ax.autoscale()
    ax.set_xlabel("plan x [mm]")
    ax.set_ylabel("plan y [mm]")
    ax.set_title(title or "Laying plan (blue = within reach, laid in id order)")
    ax.legend(loc="upper left")
    fig.tight_layout()
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def build_plan(matrix: Path | None = None, max_stones: int | None = None,
               out: Path = C.DATA_DIR / "plan.json", png: Path | None = C.DATA_DIR / "plan.png",
               prefix: bool = True, area: Path | None = None):
    if area:
        A = run_layout_pattern_on_area(load_matrix(area))
    else:
        A = load_matrix(matrix) if matrix else run_layout_pattern()
    stones, problems = stones_from_matrix(A)
    if not stones:
        raise SystemExit("no stones in the matrix")
    theta, calibrated = load_theta(stones[0])
    targets = to_place_targets(stones, theta)
    kept, dropped = crop(targets, max_stones=max_stones, prefix=prefix)
    for i, t in enumerate(kept):
        t.seq = i
    meta = {
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "source": str(matrix) if matrix else (f"area {area} -> LayoutPattern.py" if area
                                              else "pavebot/plan/LayoutPattern.py"),
        "cell_mm": C.CELL_MM, "stone_l_mm": C.STONE_L_MM, "stone_w_mm": C.STONE_W_MM,
        "theta_deg": theta, "plan_frame_calibrated": calibrated,
        "place_yaw_sign": C.PLACE_YAW_SIGN, "max_offs_mm": C.PLACE_MAX_OFFS_MM,
        "stones_total": len(stones), "stones_kept": len(kept), "problems": problems,
        "crop": "prefix" if prefix else "all-reachable",
    }
    save_plan(out, kept, meta)
    if png:
        plot_plan(png, stones, {t.id for t in kept})
    return kept, meta


def main():
    ap = argparse.ArgumentParser(description="Pattern -> robot place targets (data/plan.json)")
    ap.add_argument("--matrix", type=Path, help="matrix file (.json/.csv/.npy) instead of LayoutPattern.py")
    ap.add_argument("--area", type=Path, help="0/1 area matrix (area_from_photo --out); LayoutPattern fills it")
    ap.add_argument("--max", type=int, default=None, help="at most N stones")
    ap.add_argument("--out", type=Path, default=C.DATA_DIR / "plan.json")
    ap.add_argument("--png", type=Path, default=C.DATA_DIR / "plan.png")
    ap.add_argument("--all-reachable", action="store_true",
                    help="keep every reachable stone, not only the first reachable run")
    a = ap.parse_args()
    if a.matrix and a.area:
        raise SystemExit("use either --matrix or --area")
    kept, meta = build_plan(a.matrix, a.max, a.out, a.png, prefix=not a.all_reachable, area=a.area)
    if not meta["plan_frame_calibrated"]:
        print("WARNING: calib/plan_frame.json missing -> theta = 0 (plan x = base x). See docs/calibration.md.")
    for p in meta["problems"]:
        print("NOTE:", p)
    print(f"{meta['stones_kept']} of {meta['stones_total']} stones within reach (|dx|,|dy| <= {meta['max_offs_mm']} mm)")
    for t in kept:
        print(f"  #{t.seq:2d} stone {t.id:3d}: PLACE;{t.dx:.1f};{t.dy:.1f};{t.dz:.1f};{t.yaw:.1f}")
    print(f"-> {a.out}" + (f" and {a.png}" if a.png else ""))


if __name__ == "__main__":
    main()
