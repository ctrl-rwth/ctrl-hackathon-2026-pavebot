import numpy as np
import pytest

from pavebot import config as C
from pavebot.plan import plan_io as pio


@pytest.fixture(scope="module")
def stones():
    A = pio.run_layout_pattern()
    st, problems = pio.stones_from_matrix(A)
    return st, problems


def test_every_stone_has_two_neighbouring_cells(stones):
    st, problems = stones
    assert len(st) > 100
    assert not [p for p in problems if "cells" in p]      # only the "interior cell still 1" note allowed


def test_start_stone_is_vertical_and_first(stones):
    st, _ = stones
    assert st[0].id == 2
    assert st[0].yaw_deg == 90.0                          # LayoutPattern's R[2] says 0: wrong


def test_frame_is_right_handed(stones):
    st, _ = stones
    s = {x.id: x for x in st}
    # stone 3 lies LEFT of stone 2 in the printed matrix -> negative plan x offset
    assert s[3].x_mm < s[2].x_mm
    # stone 2 is in the bottom rows -> small y
    assert s[2].y_mm < 3 * C.CELL_MM


def test_offsets_relative_to_stone1_and_rotation(stones):
    st, _ = stones
    t0 = pio.to_place_targets(st, theta_deg=0.0, yaw_sign=1)
    assert (t0[0].dx, t0[0].dy, t0[0].yaw) == (0.0, 0.0, 0.0)
    t90 = pio.to_place_targets(st, theta_deg=90.0, yaw_sign=1)
    # rotating the plan by +90 deg maps plan (x, y) to base (-y, x)
    assert t90[1].dx == pytest.approx(-t0[1].dy, abs=0.2)
    assert t90[1].dy == pytest.approx(t0[1].dx, abs=0.2)


def test_crop_prefix_keeps_order(stones):
    st, _ = stones
    tg = pio.to_place_targets(st, 0.0)
    kept, dropped = pio.crop(tg, max_offs=400)
    ids = [t.id for t in kept]
    assert ids == sorted(ids) and ids[0] == 2
    assert all(abs(t.dx) <= 400 and abs(t.dy) <= 400 for t in kept)
