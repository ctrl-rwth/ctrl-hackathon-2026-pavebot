"""
Run logger: one folder per run = one piece of the open dataset (Hugging Face later).

data/runs/<YYYYmmdd_HHMMSS>/
    meta.json        settings, plan meta, git commit, robot target
    events.jsonl     every command sent and reply received, with timestamps and durations
    stones.csv       one row per stone: plan target, what was sent, vision result, cycle time
    frames/          camera frames (.npz) per stone, if vision was used
"""
from __future__ import annotations

import csv
import json
import subprocess
import time
from pathlib import Path

from . import config as C

STONE_FIELDS = ["seq", "stone_id", "plan_dx", "plan_dy", "plan_yaw",
                "pick_dx", "pick_dy", "pick_dz", "pick_yaw", "pick_source",
                "place_dx", "place_dy", "place_dz", "place_yaw", "place_source",
                "t_start", "t_end", "cycle_s", "result"]


def git_commit() -> str:
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=C.ROOT,
                              capture_output=True, text=True, timeout=5).stdout.strip() or "unknown"
    except Exception:
        return "unknown"


class RunLogger:
    def __init__(self, base: Path | None = None, name: str | None = None):
        base = Path(base) if base else C.DATA_DIR / "runs"
        self.dir = base / (name or time.strftime("%Y%m%d_%H%M%S"))
        (self.dir / "frames").mkdir(parents=True, exist_ok=True)
        self._events = open(self.dir / "events.jsonl", "a", encoding="utf-8")
        new = not (self.dir / "stones.csv").exists()
        self._stones_f = open(self.dir / "stones.csv", "a", newline="", encoding="utf-8")
        self._stones = csv.DictWriter(self._stones_f, fieldnames=STONE_FIELDS)
        if new:
            self._stones.writeheader()

    def meta(self, **kw) -> None:
        kw.setdefault("git_commit", git_commit())
        kw.setdefault("created", time.strftime("%Y-%m-%d %H:%M:%S"))
        (self.dir / "meta.json").write_text(json.dumps(kw, indent=2, default=str))

    def event(self, kind: str, line: str = "", seconds: float = 0.0, **kw) -> None:
        rec = {"t": round(time.time(), 3), "kind": kind, "line": line, "s": round(seconds, 3), **kw}
        self._events.write(json.dumps(rec, default=str) + "\n")
        self._events.flush()

    def on_arm_event(self, direction: str, line: str, seconds: float) -> None:
        """Pass to Arm(on_event=...)."""
        self.event(direction, line, seconds)

    def stone(self, **row) -> None:
        self._stones.writerow({k: row.get(k, "") for k in STONE_FIELDS})
        self._stones_f.flush()

    def frame_path(self, seq: int, what: str) -> Path:
        return self.dir / "frames" / f"{seq:03d}_{what}.npz"

    def close(self) -> None:
        self._events.close()
        self._stones_f.close()
