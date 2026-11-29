# Calibration and one-time checks (real robot)

Do them in this order. All need Manual mode, run speed ~25 %, someone at the e-stop.
Pendant jog settings for every reading: **tool0, wobj0, Base, Linear**.

| # | What | Time | Result file | Redo when |
|---|---|---|---|---|
| 0 | Measure stone L × W × H (calipers), joint | 2 min | `config.py` | new stones |
| 1 | Weigh gripper and stone | 5 min | `PaveTeach.mod` (`tPave`, `loadStone`) | gripper changed |
| 2 | Suction plate centred on the flange axis? | 1 min | note in `PaveTeach.mod` | gripper changed |
| 3 | Yaw sign (pick and place) | 5 min | `config.py` `PICK_YAW_SIGN`, `PLACE_YAW_SIGN` | never |
| 4 | Pick camera REF + CAL at P1 | 5 min | `calib/pick_cam.json` | camera bumped, P1 re-taught |
| 5 | Plan frame (stone 1 axis) | 2 min | `calib/plan_frame.json` | jPlaceTouch re-taught |
| 6 | Place camera REF + CAL at P3 (optional) | 5 min | `calib/place_cam.json` | camera bumped, P3 re-taught |
| 7 | Reach check of the plan in the sim | 10 min | raise `PLACE_MAX_OFFS_MM` | plan or limits changed |

## 2. Is the suction plate centred on the flange axis?
Yaw turns the gripper about the **flange axis**. If the plate centre is off that axis, every yaw
also shifts the stone sideways. Check: with the gripper at the pick contact, jog **Reorient** about the tool Z by
±20°. If the plate centre stays put, it is centred. If it swings, measure the offset and set it as the `tPave` TCP.
(CV calibration and REF must then be redone with the new TCP.)

## 3. Yaw sign
1. `PaveMain` running on the controller, **no stone** under the gripper.
2. `python tools/send.py real CARRY HOVERPICK "PICK;0;0;20;20" CARRY`
   (dz +20 keeps the cups 20 mm above the contact; the vacuum switches on and off, harmless).
3. Watch from above during the descent: which way does the plate turn for yaw +20?
4. `config.py`: `PICK_YAW_SIGN = -1` assumes **clockwise seen from above** (flange points down, so +tool Z = −base Z).
   If it turns counter-clockwise, set `+1`. Same test for PLACE (`HOVERPLACE`, `"PLACE;0;0;10;20"`) → `PLACE_YAW_SIGN`.

## 4. Pick camera REF + CAL (at P1)
Camera on the arm, arm at **P1** (`HoverPick`, via MoveAbsJ so the pose is exact).
1. Put **one stone exactly where the gripper picks** (the taught pick contact).
   Tip: run `PavePickTest` or `FinalRun` once and let the robot put the stone down at the pick contact.
   On a packed pallet: take away the stones directly around it for the calibration, or use `--index`.
2. `python -m pavebot.vision.adapter pick show` → preview png in `data/vision/`, note the index.
   If the rover's wheels / chassis or anything else fixed is in the picture and gets numbered as a stone:
   `python -m pavebot.vision.adapter pick ignore --rect X0 Y0 X1 Y1` (camera pixels = preview / 3, repeat
   for more boxes; stored in `calib/pick_cam_ignore.json`, shown hatched red in the preview). The camera is on
   the arm, so at P1 those pixels are the same every time. Keep the box tight: stones within ~10 px of it are
   treated as "edge not visible" and dropped.
3. `python -m pavebot.vision.adapter pick ref [--index k]`
4. Jog **+30 mm along base X** (Linear, Base). `python -m pavebot.vision.adapter pick calx [--index k]`
   (default `--jog 30`: on a packed pallet the neighbour is ~100 mm away, a bigger jog lets the wrong stone
   match. If the REF stone is isolated, use `--jog 100` on both steps: 3x less angle noise.)
5. Jog back, then **+30 mm along base Y**. `python -m pavebot.vision.adapter pick caly [--index k]`
6. Check the printout: singular values ≈ 1.0, det > 0, and no "REF stone appears shifted by …" warning
   (that one means the wrong stone was matched or the jog was not 30 mm in Base). Then back to P1 (`HoverPick`).
7. Test: move the stone by hand ~3 cm, `python -m pavebot.vision.adapter pick test` → the dx/dy shown should match.

## 5. Plan frame (direction of stone 1)
1. Lay stone 1 with `FinalRun` (goes to the taught place contact).
2. Flange centre over the middle of one **short** edge → note X Y (A). Over the other short edge → X Y (B).
3. `python tools/plan_frame.py --a XA YA --b XB YB` → `calib/plan_frame.json`
4. `python -m pavebot.plan.plan_io` rebuilds `data/plan.json` with the right rotation.

## 6. Place camera REF + CAL (at P3), optional
Same as 4, at **P3** (`HoverPlace`), with stone 1 lying at the taught place contact as REF stone:
`python -m pavebot.vision.adapter place ref|calx|caly`.

## 7. Reach check in the sim (before the real robot)
The plan only keeps stones within `PLACE_MAX_OFFS_MM` of stone 1 (150 mm = 1 stone!).
1. RobotStudio: virtual controller with the same three modules, PP to Routine `PaveMain`, Start.
2. Temporarily raise `PLACE_MAX_OFFS_MM` in `config.py` (e.g. 400), `python -m pavebot.plan.plan_io`.
3. `python -m pavebot.run --robot sim --yes`. Every stone that runs without a joint-limit error is reachable.
4. Keep the largest value that worked, rebuild the plan, commit.
