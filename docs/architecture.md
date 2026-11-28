# Architecture and dependency graph

## Rules
1. **Only `run.py` talks to the robot** (PaveServer accepts one client).
2. **Only `protocol.py` builds or parses message strings.**
3. Everything crossing a module boundary: **mm, degrees, robot base frame, offsets relative to the taught contacts.**
4. **Team files stay unchanged** (`LayoutPattern.py`, `stein_erkennung.py`, `luecken.py`). Adapters wrap them.
5. Every number in more than one place lives in **`config.py`** (Python) or **`PaveTeach.mod`** (RAPID).

## System
```mermaid
flowchart LR
  subgraph LAPTOP["Laptop (Python)"]
    LP["plan/LayoutPattern.py<br/>(team)"] --> PIO["plan/plan_io.py<br/>adapter"]
    PIO --> PJ[("data/plan.json")]
    SE["vision/stein_erkennung.py<br/>(team)"] --> VA["vision/adapter.py<br/>REF + CAL"]
    LK["vision/luecken.py<br/>(team)"] --> VA
    LK -. "imported by" .-> SE
    CAL[("calib/*.json")] --> VA
    CAL --> PIO
    PJ --> RUN["run.py<br/>orchestrator"]
    VA --> RUN
    RUN --> PRO["protocol.py"]
    PRO --> ARM["arm.py"]
    RUN --> LOG["log.py"]
    LOG --> DATA[("data/runs/TIME/<br/>open dataset")]
    CFG["config.py"] -.-> PIO & VA & RUN & PRO & ARM
  end
  CAM["ifm O3R VPU<br/>192.168.0.69"] -- "USB-Ethernet<br/>192.168.0.10" --> SE
  ARM == "TCP 1025<br/>MGMT 192.168.125.1" ==> PS
  subgraph CTRL["OmniCore C30, task T_ROB1 (RAPID)"]
    PS["PaveServer.mod<br/>PaveMain"] --> ST["PaveStages.mod<br/>stages + HandleCmd"]
    ST --> TE["PaveTeach.mod<br/>taught data"]
    ST --> DO1["DO1 vacuum valve<br/>(inverted: 0 = ON)"]
  end
  MOCK["tools/mock_robot.py"] -. "replaces PaveMain<br/>for testing" .-> ARM
```

## One stone (sequence)
```mermaid
sequenceDiagram
  participant R as run.py
  participant V as vision/adapter
  participant A as arm.py
  participant P as PaveMain (RAPID)
  R->>A: HOVERPICK
  A->>P: HOVERPICK
  P-->>A: HOVERPICK;0  (standing still at P1)
  R->>V: find_pick(frame)
  V-->>R: dx, dy, dz, yaw (or None -> NONE)
  R->>A: PICK;dx;dy;dz;yaw
  A->>P: PICK;...
  Note over P: 100 mm above, vacuum ON, down, wait, up, back to P1
  P-->>A: PICK;0
  R->>A: CARRY, HOVERPLACE
  R->>V: correct(frame, plan target)  (optional, small snap only)
  R->>A: PLACE;dx;dy;dz;yaw
  Note over P: 100 mm above, down, vacuum OFF, up, back to P3
  P-->>A: PLACE;0
  R->>A: CARRY
  R->>R: log stone, cycle time
```

## Python dependency tree
```
pavebot/run.py
├── pavebot/config.py
├── pavebot/protocol.py ──── config
├── pavebot/arm.py ───────── protocol, config, socket
├── pavebot/log.py ───────── config, (git)
├── pavebot/plan/plan_io.py ─ config, protocol.norm_yaw, numpy, (matplotlib for the png)
│   └── plan/LayoutPattern.py (team, run via runpy, only matrix A is read)
├── pavebot/vision/adapter.py ─ config, protocol, numpy   [only imported with --pick/--place vision]
│   ├── vision/stein_erkennung.py (team) ── numpy, cv2, luecken, ifm3dpy (camera only)
│   └── vision/luecken.py (team) ── numpy, cv2
└── tools/mock_robot.py ──── protocol, config          [only with --robot mock]
tools/plan_frame.py ──────── config
tests/ ───────────────────── everything above (pytest)
```

## RAPID dependency tree
```
PaveServer.mod  PaveMain, ServerStart, PosString
└── PaveStages.mod  InitArm, HoverPick, Carry, HoverPlace, Pick, Place, Grip, HandleCmd, Split, RefString, tests
    └── PaveTeach.mod  poses, contact poses, tool, load, limits, speeds   (data only)
helpers/ (standalone, tool0 only): PaveVerify (slow pose check), PavePickTest (hardcoded pick)
```
Load order on the controller: **PaveTeach → PaveStages → PaveServer**, then Check Program.

## Ownership
| Area | Owner | Files | May change |
|---|---|---|---|
| Arm / RAPID / protocol | Karran | `rapid/`, `protocol.py`, `arm.py`, `run.py` | protocol only with everyone |
| Vision | CV team | `vision/stein_erkennung.py`, `vision/luecken.py` | freely; keep the function names and outputs the adapter uses |
| Pattern | pattern team | `plan/LayoutPattern.py` | freely; must still end with matrix `A` (cell value k ≥ 2 = stone k, ids in laying order) |
| Adapters | whoever integrates | `vision/adapter.py`, `plan/plan_io.py` | together with the owners above |

### What the adapters rely on (don't break these)
- `stein_erkennung.erkenne_steine(xyz, gueltig, rng, amp, ohne_boden)` → list of dicts with
  `stein`, `am_rand`, `greifpunkt_m`, `_achse`, `_normale`, `_maske` (camera frame, metres).
- `stein_erkennung.KameraQuelle / DateiQuelle / DemoQuelle` with `hole_bild()` → `(xyz, amp, gueltig)`, `stop()`.
- `luecken.finde_luecken(xyz, gueltig, stein_l, stein_b, rng)` → list with `ablagepunkt_m`, `_achse`; info with `n`.
- `LayoutPattern.py`: global `A` (list of lists or array), stones as pairs of equal values.
