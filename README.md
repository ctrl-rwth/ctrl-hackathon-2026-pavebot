# Pave-bot: CTRL Construction Robotics Hackathon, challenge "Paving the Way"

An ABB GoFa (CRB 15000-10/1.52, OmniCore C30) lays paving stones from a **digital laying plan**.
The laptop runs the plan, the vision and the logging; the robot runs a small RAPID command server.
Husky is not used: the laying area is the arm's reach.

```
pattern (team) ─► plan adapter ─┐
                                ├─► run.py ─► protocol v1 ─► TCP ─► PaveMain (RAPID) ─► arm + vacuum
camera (team)  ─► vision adapter┘        └─► data/runs/ (open dataset)
```
Details: [docs/architecture.md](docs/architecture.md) (dependency graph) ·
[docs/protocol.md](docs/protocol.md) (**the contract**) · [docs/calibration.md](docs/calibration.md) ·
[docs/integration-notes.md](docs/integration-notes.md) (inconsistencies + open items)

## Status (Sat 28 Nov, 22:15)
| Level | State |
|---|---|
| L0/L1 arm | ✅ real pick + place with taught poses (`FinalRun` on the pendant, vacuum DO1 inverted) |
| Protocol v1 | ✅ Python + mock tested · ⚠️ RAPID v1 not yet compiled: **Check Program in the sim first** |
| Plan | ✅ adapter on the team pattern, cropped to reach (sim reach check pending) |
| Vision | ✅ adapter + REF/CAL maths tested on the synthetic scene · ⏳ real camera calibration |

Reach matters: at the current place cap (±150 mm) only stone 1 is in the plan; at ±400 mm the first six
(blue). The sim reach check decides (docs/calibration.md §7).

![plan](docs/img/plan_reach_400mm.png)

## Setup (Windows laptop, Python 3.9–3.12 for ifm3dpy)
```bash
git clone <team repo> && cd pavebot
python -m venv .venv && .venv\Scripts\activate        # Linux/WSL: source .venv/bin/activate
pip install -r requirements.txt
python -m pytest                                        # 21 tests, no hardware needed
```

## Quick start
```bash
python -m pavebot.plan.plan_io                         # pattern -> data/plan.json + data/plan.png
python -m pavebot.plan.area_from_photo area.jpg --cells 20 12 --out data/area.json   # drawn outline -> 0/1 area
python -m pavebot.plan.plan_io --area data/area.json   # LayoutPattern fills THAT area instead of its 25x25 test bed
python -m pavebot.run --robot mock --yes               # full loop against the mock robot
python -m pavebot.run --robot sim --yes                # RobotStudio sim (PP to Routine PaveMain -> Start first)
python -m pavebot.run --robot real --stones 1          # real robot, a person puts the stone at the pick spot
python -m pavebot.run --robot real --pick vision       # camera finds the stone (after calibration)
python tools/send.py sim PING HOVERPICK CARRY          # single commands by hand
python -m pavebot.vision.adapter pick show --demo      # vision on the team's synthetic scene
```

## RAPID side
Files in `rapid/`. Load into T_ROB1 in this order: **PaveTeach → PaveStages → PaveServer**, Check Program.
- Delete the old Pave modules first (jog tool → tool0 first, avoids "Tool data has changed").
- The controller is **shared**: leave `Wizard` and other teams' modules alone. Our entry point is
  `PaveMain` (not `main`): **PP to Routine `PaveMain` → Start**, then start Python.
- Pendant-only tests: `TestGrip`, `TestHovers`, `TestFive`, `FinalRun`, `TestDispatcher`.
- `ABB_Scalable_IO_0_DO1` is **inverted**: 0 = vacuum ON. Handled by `VAC_ON`/`VAC_OFF` in PaveStages.
- In the sim the signal must exist as a simulated DO (Configuration → I/O System → Signal).

## Repo layout
```
rapid/            PaveTeach (data) · PaveStages (stages, HandleCmd) · PaveServer (PaveMain) · helpers/
pavebot/
  config.py       every shared number (IPs, limits, stone size, yaw signs, file paths)
  protocol.py     protocol v1: the only place that formats/parses messages
  arm.py          socket client (one owner: run.py)
  run.py          orchestrator
  log.py          dataset logger -> data/runs/<time>/
  plan/           LayoutPattern.py (team, unchanged) · plan_io.py (adapter)
  vision/         stein_erkennung.py, luecken.py (team, unchanged) · adapter.py (REF + CAL)
tools/            mock_robot.py · send.py · plan_frame.py
calib/            calibration files (committed)
data/             runs, frames, plans (not in git; dataset -> Hugging Face)
tests/            pytest, no hardware
```

## How to merge your work (team rules)
1. **Branch per area**: `vision/...`, `plan/...`, `arm/...`. `main` must always run `python -m pytest`.
2. **Your own files stay yours**: CV team edits `vision/stein_erkennung.py` / `luecken.py`, pattern team edits
   `plan/LayoutPattern.py`. Keep the names the adapters use (listed in docs/architecture.md → "What the adapters rely on").
3. **Never talk to the robot from your code.** Return numbers; `run.py` sends them.
4. **Units at every boundary: mm, degrees, robot base frame.** No camera metres leave the vision adapter.
5. **Protocol changes** only in `protocol.py` + `PaveStages.mod` + `docs/protocol.md` together, agreed with Karran.
6. Before a robot slot: test against `--robot mock`, then `--robot sim`. Never debug new logic on the real robot.
7. Commit + tag every working level (`git tag L1-real`, `L2-vision`, ...). Record a video of every level.

## Safety
Manual mode with the enabling device unless the organisers allow Auto. One person at the arm e-stop,
one at the Husky e-stop (separate circuits). Python caps in `config.py` are stricter than the RAPID limits;
raise them only after the same commands ran in the sim.
