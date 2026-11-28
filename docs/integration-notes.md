# Integration notes: inconsistencies found and how the repo handles them (Sat 28 Nov, 22:15)

## Decided
| # | Inconsistency | Decision |
|---|---|---|
| 1 | RAPID expected **offsets** from the taught contact; the CV advice/format sent **absolute** base coordinates; the pattern used **cm in its own grid** | **Offsets everywhere** (`PICK;dx;dy;dz;yaw`). Small numbers, robot-side clamp, already tested on the real robot. Absolute values can be converted with the `REF` command. |
| 2 | Separator `,` (RAPID) vs `;` (CV advice) | **`;`** is the standard (a German-locale tool could write `512,3`). RAPID accepts both. |
| 3 | No `dz`: lower pallet layers impossible | `dz` added to PICK/PLACE (protocol v1). |
| 4 | Two vision calibrations (team: Kabsch with ≥4 touch points; plan: REF + CAL) | **REF + CAL** in `vision/adapter.py` on top of the team's detection. 5 min, no touching, yaw relative to the gripper comes for free. The team's Kabsch tool stays usable on its own. |
| 5 | Uncalibrated CV prints camera **metres** | The adapter refuses without a complete calibration; Python caps would block it anyway. |
| 6 | CV calibration file is for **one** photo pose; we need pick (P1) and place (P3) | `calib/pick_cam.json` and `calib/place_cam.json`. |

## Pattern generator (handled in `plan/plan_io.py`, team file unchanged)
| Bug | Effect | Adapter fix |
|---|---|---|
| `R` set inside each case is overwritten after the case | some stones get the wrong orientation | yaw from the two cells (same row = 0°, same column = 90°) |
| `R[2]` (start stone) never set | 0 although the stone is vertical | same |
| `X`, `Y` = index of **one** of the two cells (different per branch) | not the stone centre | centre = mean of both cell centres |
| `x = (n-1-col)` grows to the left, `y` grows up | left-handed = mirrored on the robot | right-handed plan frame (x right, y up as printed) |
| 10 cm cells, stones ~205 × 102 mm, joint 3–4 mm | ~5 mm error per stone | `CELL_MM = (L + joint) / 2` in `config.py` |
| Stone ids start at 2, arrays padded with zeros | off-by-two when reading X/Y | only matrix `A` is read |
| 25 × 25 cells = 2.5 m bed, Husky not used | arm reaches a few stones only | plan cropped to reach; at ±150 mm only stone 1, at ±400 mm stones 2–7 |

## Still open
| # | Item | Who |
|---|---|---|
| a | Measure stones (L, W, H) and the joint | team |
| b | Weigh gripper and stone → `tPave`, `loadStone` | Karran |
| c | Suction plate centred on the flange axis? | Karran (calibration.md §2) |
| d | Yaw signs | Karran (calibration.md §3) |
| e | Real reach of the place area (sim check) → `PLACE_MAX_OFFS_MM` | Karran |
| f | Packed pallet: stones merge in ToF; team's joint detection helps, gaps on the top layer help more (ask organisers) | CV team |
| g | Place: `luecken` needs existing paving, so stone 1 is always plan-only; slide-in direction not used yet | CV team |
| h | O3R needs a USB-Ethernet adapter (192.168.0.x), never on MGMT | team |
| i | Python-driven runs without someone holding the enabling device need Auto mode + organisers' OK | team |
| j | Motion errors stop the RAPID program (no status 2 yet): run.py times out and stops | known |
