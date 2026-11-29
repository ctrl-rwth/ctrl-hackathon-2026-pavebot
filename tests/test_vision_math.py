"""REF + CAL maths on the team's own synthetic scene (stein_erkennung.DemoQuelle)."""
import math

import numpy as np
import pytest

from pavebot import config as C
from pavebot.plan.plan_io import PlaceTarget
from pavebot.vision import adapter as V

se = V.se


def make_scene(phi_deg):
    phi = math.radians(phi_deg)
    R = np.array([[math.cos(phi), -math.sin(phi)], [math.sin(phi), math.cos(phi)]])

    def scene(off_base_mm=(0, 0), yaw=20.0):
        d = se.DemoQuelle()
        w = R @ (np.array(off_base_mm, float) / 1000.0)
        d.steine = [(0.70 + w[0], 0.0 + w[1], yaw)]
        return d.hole_bild()
    return scene


def calibrate(scene, jog=100.0):
    dets, _ = V.detect_stones(scene())
    assert len(dets) == 1
    cal = V.CamCalib.from_ref(dets[0], "test")
    for which, off in (("calx", (-jog, 0)), ("caly", (0, -jog))):     # robot +jog -> stone -jog
        d, _ = V.detect_stones(scene(off))
        cal.add_cal(which, V._pick_detection(d, None, near=cal.c0), jog)
    return cal


@pytest.mark.parametrize("phi", [30, -110])
def test_offsets_recovered(phi):
    scene = make_scene(phi)
    cal = calibrate(scene)
    assert cal.d["check"]["det"] > 0
    for true in [(30, -20, 15), (-40, 25, -25), (10, 40, 8)]:
        d, _ = V.detect_stones(scene(true[:2], 20 + true[2]))
        dx, dy, dz, yb = cal.to_offsets(d[0].point, d[0].axis)
        assert math.hypot(dx - true[0], dy - true[1]) < 6.0      # synthetic camera is coarse
        assert abs(yb - true[2]) < 4.0
        assert abs(dz) < 3.0


def test_place_snaps_only_close_to_plan(monkeypatch):
    scene = make_scene(0)
    cal = calibrate(scene)
    pv = V.PlaceVision.__new__(V.PlaceVision)
    pv.calib, pv.rng = cal, np.random.default_rng(1)
    gap_frame_det, _ = V.detect_stones(scene((105, 3), 20))         # pretend: a gap 105/3 mm away
    gap = gap_frame_det[0]
    monkeypatch.setattr(V, "detect_gaps", lambda frame, rng=None: ([gap], [], {}))
    near = PlaceTarget(1, 4, 100.0, 0.0, 0.0, 0.0, 0, 0, 0)
    far = PlaceTarget(1, 4, 160.0, 0.0, 0.0, 0.0, 0, 0, 0)
    c = pv.correct(None, near)
    assert c is not None and abs(c.dx - 105) < 6 and c.moved_mm <= C.PLACE_SNAP_MM
    assert pv.correct(None, far) is None                             # > 20 mm away: keep the plan


def test_uncalibrated_is_refused(tmp_path):
    with pytest.raises(V.VisionError):
        V.PickVision(tmp_path / "missing.json")


def test_cal_warns_when_shift_does_not_match_jog():
    """calx with the wrong --jog (or the wrong stone) must be flagged, not silently accepted."""
    scene = make_scene(0)
    dets, _ = V.detect_stones(scene())
    cal = V.CamCalib.from_ref(dets[0], "test")
    d, _ = V.detect_stones(scene((-100, 0)))                      # stone moved 100 mm ...
    notes = cal.add_cal("calx", V._pick_detection(d, None, near=cal.c0), 30.0)   # ... but we claim 30
    assert any("shifted by" in n for n in notes)
    d, _ = V.detect_stones(scene((0, -100)))
    notes = cal.add_cal("caly", V._pick_detection(d, None, near=cal.c0), 100.0)
    assert not any("shifted by" in n for n in notes)


def test_ignore_mask_removes_detections(tmp_path):
    calib_file = tmp_path / "pick_cam.json"
    frame = make_scene(0)()
    dets, _ = V.detect_stones(frame)
    assert len(dets) == 1
    assert V.load_ignore(calib_file, frame[2].shape) is None
    V.add_ignore(calib_file, (0, 0, frame[2].shape[1], frame[2].shape[0]))   # whole image
    ign = V.load_ignore(calib_file, frame[2].shape)
    assert ign.all()
    dets, _ = V.detect_stones(frame, ignore=ign)
    assert dets == []
