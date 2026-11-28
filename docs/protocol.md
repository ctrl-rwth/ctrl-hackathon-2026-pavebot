# Protocol v1: laptop ↔ robot

The single contract between the Python side and the RAPID side.
Implemented in `pavebot/protocol.py` (Python) and `rapid/PaveStages.mod` → `HandleCmd` (RAPID).
**Change it only in both places at once, and bump the version here.**

## Transport
| | |
|---|---|
| Link | TCP, laptop = client, robot = server (`PaveMain` in `PaveServer.mod`) |
| Address | real: `192.168.125.1:1025` (MGMT port) · sim: `127.0.0.1:1025` · mock: `127.0.0.1:10250` |
| Clients | **one at a time.** Only `pavebot/run.py` (or a test tool) connects. |
| Message | one command per send, ASCII, ≤ 80 characters (RAPID string limit), no terminator needed |
| Reply | one line ending in `\n` |
| Handshake | send → wait for the reply → only then send the next command (no queuing) |

## Format
- Fields separated by **`;`** (RAPID also accepts `,`, so old `PICK,dx,dy,yaw` lines still work).
- Decimal **point**, one decimal place (`12.3`). Never locale-formatted numbers.

## Units and frames, the rules everybody uses
| Quantity | Unit | Frame / meaning |
|---|---|---|
| `dx`, `dy` | mm | **robot base frame** (wobj0) X / Y |
| `dz` | mm | base Z, + = up |
| `yaw` | deg | rotation about the **flange axis** (points straight down at the contact poses) |
| reference | – | **relative to the taught contact pose**: `jPickTouch` for PICK, `jPlaceTouch` for PLACE |
| tool | – | `tPave` = flange centre (TCP 0,0,0) + gripper mass. All robot coordinates are flange coordinates. |

`PICK;0;0;0;0` = exactly the taught pick contact. `PLACE;0;0;0;0` = exactly the taught place contact = **stone 1 of the plan**.

## Commands
| Laptop → robot | Robot does | Reply |
|---|---|---|
| `PING` | nothing | `PING;0` |
| `HOVERPICK` | MoveAbsJ to P1 (pick hover = pick photo pose) | `HOVERPICK;<s>` |
| `CARRY` (or `HOME`) | MoveAbsJ to P2 (carry / rest) | `CARRY;<s>` |
| `HOVERPLACE` | MoveAbsJ to P3 (place hover = place photo pose) | `HOVERPLACE;<s>` |
| `PICK;dx;dy;dz;yaw` | from P1: 100 mm above target, **vacuum on**, down, wait, up, back to P1 | `PICK;<s>` |
| `PLACE;dx;dy;dz;yaw` | from P3: 100 mm above target, down, **vacuum off**, wait, up, back to P3 | `PLACE;<s>` |
| `PICK;dx;dy;yaw` | legacy (dz = 0) | `PICK;<s>` |
| `REF` | nothing | `REF;0;px;py;pz;qx;qy;qz` (pick + place contact, flange xyz, base frame) |
| `POS` | nothing | `POS;0;x;y;z` (current flange xyz) |
| `NONE` | nothing ("vision found nothing") | `NONE;0` |

`<s>` status: **0** done · **1** rejected (limits or unparsable numbers; the robot did not move) · **2** motion error (reserved, not implemented yet) · **9** unknown command.

## Required order (the robot does not check it; the mock robot warns)
```
CARRY → HOVERPICK → [photo] → PICK → CARRY → HOVERPLACE → [photo] → PLACE → CARRY → (next stone)
```
- Photos only **after** the `HOVERPICK;0` / `HOVERPLACE;0` reply: the arm is standing still at the photo pose.
- Never go HOVERPICK ↔ HOVERPLACE directly: the safe path goes through CARRY.

## Limits
| | Python caps (`config.py`) | RAPID limits (`PaveTeach.mod`) |
|---|---|---|
| PICK \|dx\|, \|dy\| | 50 mm | 150 mm |
| PLACE \|dx\|, \|dy\| | 150 mm | 400 mm |
| \|dz\| | pick 20 / place 10 mm | 100 mm |
| \|yaw\| | pick 30 / place 90 deg | 90 deg |

Python refuses before sending (`LimitError`); RAPID is the last safety net (status 1).
Raise the Python caps **only** after the same commands ran in the RobotStudio sim.

## Failure behaviour
- Status ≠ 0 → `run.py` stops and logs it.
- **Motion errors (out of reach, joint limit, collision) stop the RAPID program.** The laptop then
  gets no reply → timeout (`SOCKET_TIMEOUT_S`) → `run.py` stops. Fix on the pendant, PP to Routine
  `PaveMain`, restart `run.py --start-at <seq>`.

## Examples
```
PING                      -> PING;0
HOVERPICK                 -> HOVERPICK;0
PICK;12.5;-3.0;0.0;8.0    -> PICK;0
PICK;400;0;0;0            -> PICK;1        (rejected, no motion)
FLY                       -> FLY;9
REF                       -> REF;0;-718.6;-345.1;-272.4;197.4;-549.2;-443.0
```

## Not in v1 (planned)
- Slide-in direction for PLACE (`luecken` `einschub_richtung`): approach a few mm off, then move into the corner.
- Status 2 from an ERROR handler instead of stopping the program.
