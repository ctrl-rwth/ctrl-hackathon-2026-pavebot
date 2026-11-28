"""
Orchestrator: the ONLY program that talks to the robot.

One stone = HOVERPICK -> (photo) -> PICK -> CARRY -> HOVERPLACE -> (photo) -> PLACE -> CARRY

    python -m pavebot.run --robot mock --yes                  # full loop against the mock robot
    python -m pavebot.run --robot sim  --yes                  # RobotStudio virtual controller (PaveMain running)
    python -m pavebot.run --robot real --stones 3             # real robot, human puts a stone at the pick spot
    python -m pavebot.run --robot real --pick vision          # camera finds the stone on the pallet
    python -m pavebot.run --robot sim --dry                   # print the commands, connect to nothing

Before a real run: PaveMain running on the controller (PP to Routine PaveMain -> Start),
pendant in the mode the organisers allow, one person at each e-stop.
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

from . import config as C
from . import protocol as P
from .arm import Arm, RobotError
from .log import RunLogger
from .plan import plan_io


class DryArm:
    """Prints instead of sending (for checking a plan)."""

    def __init__(self, *a, **k):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        pass

    def _p(self, cmd: P.Command):
        print("   would send:", cmd.encode())
        return P.Reply(cmd.name, 0, (), "")

    def ping(self): return self._p(P.ping())
    def hover_pick(self): return self._p(P.hover_pick())
    def carry(self): return self._p(P.carry())
    def hover_place(self): return self._p(P.hover_place())
    def none(self): return self._p(P.none())
    def pick(self, *v): return self._p(P.pick(*v))
    def place(self, *v): return self._p(P.place(*v))
    def ref(self): return {"pick": (0, 0, 0), "place": (0, 0, 0)}


def ask(msg: str, yes: bool, default: str = "") -> str:
    if yes:
        return default
    try:
        return input(msg).strip().lower()
    except EOFError:
        return "q"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Pave-bot orchestrator")
    ap.add_argument("--robot", choices=["mock", "sim", "real"], default="mock")
    ap.add_argument("--host", help="override the robot IP")
    ap.add_argument("--plan", type=Path, default=C.DATA_DIR / "plan.json")
    ap.add_argument("--stones", type=int, default=None, help="lay at most N stones")
    ap.add_argument("--start-at", type=int, default=0, help="resume at plan seq k")
    ap.add_argument("--pick", choices=["fixed", "vision"], default="fixed",
                    help="fixed: a person puts each stone at the taught pick spot")
    ap.add_argument("--place", choices=["plan", "vision"], default="plan",
                    help="vision: snap the plan target to a detected L-corner (small corrections only)")
    ap.add_argument("--vision-file", help="use a saved frame (.npz) instead of the camera (testing)")
    ap.add_argument("--vision-demo", action="store_true", help="synthetic camera scene (testing)")
    ap.add_argument("--yes", action="store_true", help="no questions (mock / sim)")
    ap.add_argument("--dry", action="store_true", help="print commands, connect to nothing")
    a = ap.parse_args(argv)

    # ---------------------------------------------------------------- plan
    if not a.plan.exists():
        print(f"{a.plan} missing -> building it from the pattern generator")
        plan_io.build_plan(out=a.plan, png=a.plan.with_suffix(".png"))
    targets = plan_io.load_plan(a.plan)[a.start_at:]
    if a.stones is not None:
        targets = targets[:a.stones]
    if not targets:
        print("nothing to lay (plan empty after --start-at / --stones)")
        return 1
    print(f"plan: {len(targets)} stone(s) from {a.plan}")

    # ---------------------------------------------------------------- vision (only if asked for)
    cam = pickv = placev = None
    if a.pick == "vision" or a.place == "vision":
        from .vision import adapter as V
        cam = V.open_source(a.vision_file, a.vision_demo)
        pickv = V.PickVision() if a.pick == "vision" else None
        placev = V.PlaceVision() if a.place == "vision" else None

    # ---------------------------------------------------------------- robot
    stop_mock = mock = None
    if a.robot == "mock" and not a.dry:
        sys.path.insert(0, str(C.ROOT))
        from tools.mock_robot import start_in_thread
        mock, stop_mock, _ = start_in_thread(verbose=False)
    if a.robot == "real" and not a.dry:
        print("\nREAL ROBOT. PaveMain running? Mode allowed by the organisers? Someone at each e-stop?")
        if ask("type 'go' to start: ", False) != "go":
            print("aborted")
            return 1

    log = RunLogger()
    log.meta(robot=a.robot, host=a.host, plan=str(a.plan), stones=len(targets), pick=a.pick,
             place=a.place, caps={"pick": [C.PICK_MAX_OFFS_MM, C.PICK_MAX_DZ_MM, C.PICK_MAX_YAW_DEG],
                                  "place": [C.PLACE_MAX_OFFS_MM, C.PLACE_MAX_DZ_MM, C.PLACE_MAX_YAW_DEG]})
    print("log:", log.dir)

    arm = DryArm() if a.dry else Arm(a.host or a.robot, on_event=log.on_arm_event)
    laid, t_run = 0, time.time()
    try:
        with arm:
            arm.ping()
            ref = arm.ref()
            log.event("ref", str(ref))
            arm.carry()
            for tg in targets:
                t0 = time.time()
                row = {"seq": tg.seq, "stone_id": tg.id, "plan_dx": tg.dx, "plan_dy": tg.dy,
                       "plan_yaw": tg.yaw, "t_start": round(t0, 3)}
                print(f"\nstone #{tg.seq} (id {tg.id})")

                # ---- pick
                arm.hover_pick()
                pick = (0.0, 0.0, 0.0, 0.0)
                row["pick_source"] = "fixed"
                if pickv is None:
                    if ask("  put a stone at the pick spot, Enter (q = stop): ", a.yes) == "q":
                        break
                else:
                    while True:
                        frame = V.grab(cam)
                        V.save_frame(log.frame_path(tg.seq, "pick"), frame)
                        res = pickv.find_pick(frame)
                        if res is not None:
                            pick, row["pick_source"] = (res.dx, res.dy, res.dz, res.yaw), "vision"
                            log.event("vision_pick", "", 0, candidates=res.candidates)
                            break
                        arm.none()
                        c = ask("  no stone found: [r]etry photo, [f]ixed spot, [q]uit: ", a.yes, "q")
                        if c == "f":
                            break
                        if c != "r":
                            raise KeyboardInterrupt
                print(f"  PICK  {pick}")
                arm.pick(*pick)
                row.update(pick_dx=pick[0], pick_dy=pick[1], pick_dz=pick[2], pick_yaw=pick[3])
                arm.carry()

                # ---- place
                arm.hover_place()
                place = (tg.dx, tg.dy, tg.dz, tg.yaw)
                row["place_source"] = "plan"
                if placev is not None:
                    frame = V.grab(cam)
                    V.save_frame(log.frame_path(tg.seq, "place"), frame)
                    corr = placev.correct(frame, tg)
                    if corr is not None:
                        place, row["place_source"] = (corr.dx, corr.dy, corr.dz, corr.yaw), "vision"
                        log.event("vision_place", "", 0, moved_mm=corr.moved_mm, turned_deg=corr.turned_deg)
                print(f"  PLACE {place}  ({row['place_source']})")
                arm.place(*place)
                row.update(place_dx=place[0], place_dy=place[1], place_dz=place[2], place_yaw=place[3])
                arm.carry()

                t1 = time.time()
                row.update(t_end=round(t1, 3), cycle_s=round(t1 - t0, 1), result="ok")
                log.stone(**row)
                laid += 1
                print(f"  done in {t1 - t0:.1f} s")
    except KeyboardInterrupt:
        print("\nstopped by user")
    except (RobotError, P.LimitError, P.ProtocolError, OSError) as e:
        log.event("error", str(e))
        print(f"\nSTOPPED: {e}")
        print("Check the pendant. After fixing: --start-at <next seq>.")
    finally:
        if cam is not None:
            cam.stop()
        if stop_mock is not None:
            stop_mock.set()

    hours = (time.time() - t_run) / 3600.0
    area = laid * C.STONE_L_MM * C.STONE_W_MM / 1e6
    rate = area / hours if hours > 0 and laid and not a.dry else 0.0
    summary = {"laid": laid, "total_s": round(hours * 3600, 1),
               "s_per_stone": round(hours * 3600 / laid, 1) if laid else None,
               "m2": round(area, 3), "m2_per_h": round(rate, 2)}
    log.event("summary", "", 0, **summary)
    log.close()
    print(f"\n{laid} stone(s) laid, {summary['s_per_stone']} s/stone, {summary['m2_per_h']} m2/h  -> {log.dir}")
    if mock is not None:
        print(f"mock robot: {len(mock.warnings)} sequence warning(s)" +
              "".join(f"\n  - {w}" for w in mock.warnings))
    return 0 if laid == len(targets) else 2


if __name__ == "__main__":
    raise SystemExit(main())
