"""End to end: orchestrator + arm client + mock robot (same rules as RAPID)."""
import pytest

from pavebot import arm as A
from pavebot import config as C
from pavebot import protocol as P
from pavebot import run
from pavebot.plan import plan_io as pio
from tools.mock_robot import start_in_thread


@pytest.fixture
def mock():
    robot, stop, t = start_in_thread(port=C.MOCK_PORT, verbose=False)
    yield robot
    stop.set()
    t.join(2)


def test_rapid_limits_and_legacy(mock):
    with A.Arm("mock") as arm:
        assert arm.ping().ok
        assert arm.ref()["pick"][0] == pytest.approx(-718.6)
        arm.hover_pick()
        # bypass the Python caps to check the robot-side limit (RAPID MAX_OFFS_PICK = 150)
        r = arm.send(P.Command("PICK", (200.0, 0.0, 0.0, 0.0)), expect_ok=False)
        assert r.status == 1
        r = arm.send(P.Command("PICK", (0.0, 0.0, 0.0)), expect_ok=False)   # legacy dx;dy;yaw
        assert r.ok
        r = arm.send(P.Command("NONE"), expect_ok=False)
        assert r.ok
        with pytest.raises(A.RobotError):
            arm.send(P.Command("PICK", (0.0, 0.0, 0.0, 95.0)))              # RAPID MAX_YAW 90


def test_full_run_against_mock(tmp_path, monkeypatch):
    A_ = pio.run_layout_pattern()
    st, _ = pio.stones_from_matrix(A_)
    tg = pio.to_place_targets(st, 0.0)
    kept, _ = pio.crop(tg, max_offs=150, prefix=False)
    plan = tmp_path / "plan.json"
    pio.save_plan(plan, kept, {"test": True})
    monkeypatch.setattr(C, "DATA_DIR", tmp_path)
    rc = run.main(["--robot", "mock", "--yes", "--plan", str(plan)])
    assert rc == 0
