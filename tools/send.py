"""
Send single protocol commands by hand (checks, debugging). Python caps still apply.

    python tools/send.py sim PING HOVERPICK "PICK;0;0;20;20" CARRY
    python tools/send.py real                       # interactive: type commands, empty line = quit
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from pavebot import protocol as P          # noqa: E402
from pavebot.arm import Arm, RobotError    # noqa: E402


def one(arm, line):
    cmd = P.parse_command(line)
    if cmd.name in ("PICK", "PLACE") and len(cmd.values) == 4:
        P.check_caps(cmd.name, *cmd.values)
    r = arm.send(cmd, expect_ok=False)
    print(f"{cmd.encode():32s} -> {r.raw}  ({r.text})")
    return r


if len(sys.argv) < 2 or sys.argv[1] not in ("real", "sim", "mock"):
    raise SystemExit(__doc__)
with Arm(sys.argv[1]) as arm:
    cmds = sys.argv[2:]
    try:
        if cmds:
            for c in cmds:
                try:
                    one(arm, c)
                except (P.ProtocolError, P.LimitError) as e:
                    print(f"{c:32s} -> not sent: {e}")
        else:
            while True:
                line = input("> ").strip()
                if not line:
                    break
                try:
                    one(arm, line)
                except (P.ProtocolError, P.LimitError) as e:
                    print("not sent:", e)
    except RobotError as e:
        print("ROBOT:", e)
