"""
Laptop <-> robot protocol v1. The ONLY place that builds or parses message strings.

One command per TCP message, fields separated by ';' (RAPID also accepts ','),
decimal point, no terminator needed. Units: mm, degrees, robot base frame.
Offsets are RELATIVE to the taught contact poses (jPickTouch / jPlaceTouch).

    Laptop -> robot                     Robot -> laptop
    PING                                PING;0
    HOVERPICK | CARRY | HOVERPLACE      <CMD>;<status>
    PICK;dx;dy;dz;yaw                   PICK;<status>
    PLACE;dx;dy;dz;yaw                  PLACE;<status>
    REF                                 REF;0;px;py;pz;qx;qy;qz   (pick + place contact, flange xyz)
    POS                                 POS;0;x;y;z               (current flange xyz)
    NONE                                NONE;0                    (nothing to do, no motion)

    status: 0 done, 1 rejected (limits / parse), 2 motion error, 9 unknown command
Full spec: docs/protocol.md
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from . import config as C

SEP = ";"
MAX_LEN = 80                      # RAPID string limit
STATUS_TEXT = {0: "done", 1: "rejected", 2: "motion error", 9: "unknown command"}
MOTION_CMDS = {"HOVERPICK", "CARRY", "HOME", "HOVERPLACE", "PICK", "PLACE"}
KNOWN_CMDS = MOTION_CMDS | {"PING", "REF", "POS", "NONE"}


class ProtocolError(ValueError):
    """Malformed message."""


class LimitError(ValueError):
    """Target outside the Python-side safety caps (config.py)."""


def norm_yaw(deg: float) -> float:
    """Stone is 180 deg symmetric: map any angle to (-90, 90]."""
    a = (float(deg) + 90.0) % 180.0 - 90.0
    return 90.0 if a == -90.0 else a


def _fmt(v: float) -> str:
    if not math.isfinite(v):
        raise ProtocolError(f"not a finite number: {v!r}")
    s = f"{v:.1f}"
    return "0.0" if s == "-0.0" else s


@dataclass(frozen=True)
class Command:
    name: str
    values: tuple = field(default_factory=tuple)

    def encode(self) -> str:
        if self.name not in KNOWN_CMDS:
            raise ProtocolError(f"unknown command {self.name!r}")
        line = SEP.join([self.name] + [_fmt(v) for v in self.values])
        if len(line) > MAX_LEN:
            raise ProtocolError(f"message longer than {MAX_LEN} chars: {line}")
        return line


@dataclass(frozen=True)
class Reply:
    cmd: str
    status: int
    values: tuple
    raw: str

    @property
    def ok(self) -> bool:
        return self.status == 0

    @property
    def text(self) -> str:
        return STATUS_TEXT.get(self.status, f"status {self.status}")


def _split(line: str) -> list[str]:
    line = line.strip().replace(",", SEP)
    return [p.strip() for p in line.split(SEP) if p.strip() != ""]


def parse_reply(line: str) -> Reply:
    parts = _split(line)
    if len(parts) < 2:
        raise ProtocolError(f"bad reply: {line!r}")
    try:
        status = int(float(parts[1]))
        values = tuple(float(p) for p in parts[2:])
    except ValueError as e:
        raise ProtocolError(f"bad reply: {line!r}") from e
    return Reply(parts[0].upper(), status, values, line.strip())


def parse_command(line: str) -> Command:
    """Used by the mock robot (and tests) to read what the laptop sent."""
    parts = _split(line)
    if not parts:
        raise ProtocolError("empty command")
    try:
        values = tuple(float(p) for p in parts[1:])
    except ValueError as e:
        raise ProtocolError(f"bad number in {line!r}") from e
    return Command(parts[0].upper(), values)


# ---------------------------------------------------------------- caps
def check_caps(kind: str, dx: float, dy: float, dz: float, yaw: float) -> None:
    if kind == "PICK":
        lim = (C.PICK_MAX_OFFS_MM, C.PICK_MAX_DZ_MM, C.PICK_MAX_YAW_DEG)
    elif kind == "PLACE":
        lim = (C.PLACE_MAX_OFFS_MM, C.PLACE_MAX_DZ_MM, C.PLACE_MAX_YAW_DEG)
    else:
        raise ValueError(kind)
    offs, dzmax, yawmax = lim
    problems = []
    if abs(dx) > offs or abs(dy) > offs:
        problems.append(f"|dx|,|dy| <= {offs} mm (got {dx:.1f}, {dy:.1f})")
    if abs(dz) > dzmax:
        problems.append(f"|dz| <= {dzmax} mm (got {dz:.1f})")
    if abs(yaw) > yawmax:
        problems.append(f"|yaw| <= {yawmax} deg (got {yaw:.1f})")
    if problems:
        raise LimitError(f"{kind} outside caps: " + "; ".join(problems))


# ---------------------------------------------------------------- command builders
def ping() -> Command: return Command("PING")
def hover_pick() -> Command: return Command("HOVERPICK")
def carry() -> Command: return Command("CARRY")
def hover_place() -> Command: return Command("HOVERPLACE")
def ref() -> Command: return Command("REF")
def pos() -> Command: return Command("POS")
def none() -> Command: return Command("NONE")


def pick(dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, yaw: float = 0.0, check: bool = True) -> Command:
    if check:
        check_caps("PICK", dx, dy, dz, yaw)
    return Command("PICK", (dx, dy, dz, yaw))


def place(dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, yaw: float = 0.0, check: bool = True) -> Command:
    if check:
        check_caps("PLACE", dx, dy, dz, yaw)
    return Command("PLACE", (dx, dy, dz, yaw))
