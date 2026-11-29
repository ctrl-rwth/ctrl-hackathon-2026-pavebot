"""area_from_photo (drawn outline -> 0/1 matrix) and plan_io --area (LayoutPattern on that matrix)."""
import json

import cv2
import numpy as np
import pytest

from pavebot.plan import area_from_photo as af
from pavebot.plan import plan_io as pio


@pytest.fixture(scope="module")
def photo(tmp_path_factory):
    """Synthetic 'photo': blue pen on squared paper, outline with a small gap, an inner loop
    (excluded section) and a dimension line with a number that must be ignored."""
    img = np.full((600, 800, 3), 245, np.uint8)
    for x in range(0, 800, 25):                              # grid paper
        cv2.line(img, (x, 0), (x, 599), (200, 200, 200), 1)
    for y in range(0, 600, 25):
        cv2.line(img, (0, y), (799, y), (200, 200, 200), 1)
    pen = (160, 40, 20)                                      # BGR blue-ish ink
    pts = np.array([[100, 80], [620, 80], [620, 480], [300, 480], [100, 300]], np.int32)
    cv2.polylines(img, [pts], True, pen, 3)
    cv2.line(img, (600, 80), (640, 80), (245, 245, 245), 6)  # a 40 px gap in the stroke
    cv2.rectangle(img, (420, 180), (560, 300), pen, 3)       # excluded section
    cv2.line(img, (100, 540), (620, 540), pen, 3)            # dimension line
    cv2.putText(img, "40", (330, 580), cv2.FONT_HERSHEY_SIMPLEX, 1.2, pen, 3)
    p = tmp_path_factory.mktemp("area") / "outline.png"
    cv2.imwrite(str(p), img)
    return p


def test_matrix_shape_border_and_hole(photo):
    A, info = af.area_from_photo(photo, 20, 15, return_info=True)
    assert info["sides"] == 5 and info["holes"] == 1         # the intended polygon, not the wobble
    assert abs(info["tilt_deg"]) < 3
    assert A.shape[0] == 17 and 18 <= A.shape[1] <= 22      # 520x400 px -> ~20x15 cells + 0 border
    assert not A[0].any() and not A[-1].any() and not A[:, 0].any() and not A[:, -1].any()
    inner = A[1:-1, 1:-1]
    assert inner[0, -1] == 1                                 # top-right corner is inside despite the gap
    assert inner[-1, 0] == 0                                 # cut-off bottom-left corner is outside
    assert inner[-1, -1] == 1
    # excluded section: cells around the centre of the inner rectangle are 0
    r, c = round((240 - 80) / 400 * 15), round((490 - 100) / 520 * 20)
    assert inner[r, c] == 0
    assert 0.55 < inner.mean() < 0.9
    # snapped edges: the top row is one solid straight run
    assert inner[0].all()


def test_start_cells_bottom_right_vertical_pair():
    area = np.zeros((6, 6), int)
    area[1:5, 1:5] = 1
    area[4, 4] = 0                                           # bottom-right free cell has no partner above
    assert pio.start_cells(area) == (4, 3)


def test_plan_from_area(photo, tmp_path):
    A = af.area_from_photo(photo, 20, 15)
    area_json = tmp_path / "area.json"
    area_json.write_text(json.dumps(A.tolist()))
    kept, meta = pio.build_plan(out=tmp_path / "plan.json", png=None, area=area_json)
    assert meta["stones_total"] > 40
    assert not [p for p in meta["problems"] if "cells" in p]
    assert kept and kept[0].id == 2
    assert kept[0].dx == kept[0].dy == 0.0
    # nothing was laid in the excluded section or outside the area
    filled = pio.run_layout_pattern_on_area(A)
    sq = np.zeros(filled.shape, int)
    sq[:A.shape[0], :A.shape[1]] = A                         # the area padded to a square
    assert np.all(filled[sq == 0] == 0)


def test_layout_pattern_unchanged_still_runs():
    A = pio.run_layout_pattern()
    assert A.shape == (25, 25) and A.max() > 100
