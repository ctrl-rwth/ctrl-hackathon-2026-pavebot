"""
Pave-bot configuration: every number that more than one module needs lives HERE.

Units everywhere: millimetres, degrees, robot base frame (wobj0).
Values marked TODO are placeholders until measured on the real setup.
"""
from pathlib import Path

# ---------------------------------------------------------------- paths
ROOT = Path(__file__).resolve().parent.parent
CALIB_DIR = ROOT / "calib"
DATA_DIR = ROOT / "data"
LAYOUT_PATTERN_FILE = Path(__file__).resolve().parent / "plan" / "LayoutPattern.py"

# ---------------------------------------------------------------- robot link
ROBOT_HOSTS = {
    "real": "192.168.125.1",   # OmniCore MGMT port (laptop gets 192.168.125.x via DHCP)
    "sim": "127.0.0.1",        # RobotStudio virtual controller on this laptop
    "mock": "127.0.0.1",       # tools/mock_robot.py
}
ROBOT_PORT = 1025              # PaveServer (PaveMain) on the controller / virtual controller
MOCK_PORT = 10250              # mock robot uses its own port, so it never clashes with the sim
SOCKET_TIMEOUT_S = 180.0       # longest single command (slow moves at 25 % run speed)

# ---------------------------------------------------------------- camera (ifm O3R)
CAMERA_IP = "192.168.0.69"     # VPU factory IP; laptop needs a 2nd NIC (USB-Ethernet) at 192.168.0.10
CAMERA_PORT = None             # None = first 3D port found
VISION_OHNE_BODEN = False      # True if the camera only sees the top layer (no floor) at P1

# ---------------------------------------------------------------- stones (TODO: measure with calipers)
STONE_L_MM = 200.0
STONE_W_MM = 100.0
STONE_H_MM = 80.0
JOINT_MM = 3.0                 # nib joint when laid tight
CELL_MM = (STONE_L_MM + JOINT_MM) / 2.0   # pattern grid cell = half a stone + half a joint

# ---------------------------------------------------------------- safety caps (Python side)
# Stricter than RAPID (RAPID: MAX_OFFS_PICK 150, MAX_OFFS_PLACE 400, MAX_DZ 100, MAX_YAW 90).
# Raise them only after the same commands ran cleanly in the RobotStudio sim.
PICK_MAX_OFFS_MM = 50.0
PICK_MAX_DZ_MM = 20.0
PICK_MAX_YAW_DEG = 30.0
PLACE_MAX_OFFS_MM = 150.0      # reach around the taught place contact (Husky is not used)
PLACE_MAX_DZ_MM = 10.0
PLACE_MAX_YAW_DEG = 90.0

# ---------------------------------------------------------------- conventions (verify once, see docs/calibration.md)
# The flange points straight DOWN at the contact poses, so a positive rotation about the
# tool z axis is a NEGATIVE rotation about base z. RAPID yaw = SIGN * (yaw in base frame).
PICK_YAW_SIGN = -1
PLACE_YAW_SIGN = -1

# Place correction from vision (luecken): only accepted close to the plan target
PLACE_SNAP_MM = 20.0
PLACE_SNAP_DEG = 5.0

# ---------------------------------------------------------------- calibration files
PICK_CALIB_FILE = CALIB_DIR / "pick_cam.json"      # REF + CAL at P1 (pick photo pose)
PLACE_CALIB_FILE = CALIB_DIR / "place_cam.json"    # REF + CAL at P3 (place photo pose)
PLAN_FRAME_FILE = CALIB_DIR / "plan_frame.json"    # direction of stone 1's long axis in base

# ---------------------------------------------------------------- mock robot answers to REF
MOCK_REF = (-718.6, -345.1, -272.4, 197.4, -549.2, -443.0)  # pick xyz, place xyz (flange, base frame)

# any-stone pick mode
PICK_MODE = 'any'
PICK_MAX_OFFS_MM = 140.0
PICK_MAX_DZ_MM = 95.0
PICK_MAX_YAW_DEG = 90.0
PICK_CLEAR_MARGIN_MM = 40.0

# S4 final settings
PICK_MODE = 'ref'
PICK_USE_DZ = False
PICK_MAX_OFFS_MM = 50.0
PICK_MAX_RADIAL_MM = 35.0
PICK_MAX_DZ_MM = 20.0
PICK_MAX_YAW_DEG = 30.0

# S4 final settings
PICK_MODE = 'ref'
PICK_USE_DZ = False
PICK_MAX_OFFS_MM = 50.0
PICK_MAX_RADIAL_MM = 35.0
PICK_MAX_DZ_MM = 20.0
PICK_MAX_YAW_DEG = 30.0

# S4 final
PICK_MODE = 'ref'
PICK_USE_DZ = False
PICK_MAX_OFFS_MM = 50.0
PICK_MAX_RADIAL_MM = 35.0
PICK_MAX_DZ_MM = 20.0
PICK_MAX_YAW_DEG = 30.0
PLACE_MAX_OFFS_MM = 300.0
JOINT_MM = 15.0
CELL_MM = (STONE_L_MM + JOINT_MM) / 2.0

# ===== S4 FINAL (last block wins) =====
PICK_MODE = 'any'
PICK_USE_DZ = False
PICK_MAX_OFFS_MM = 140.0
PICK_MAX_DZ_MM = 20.0
PICK_MAX_YAW_DEG = 30.0
PICK_CLEAR_MARGIN_MM = 40.0
PLACE_MAX_OFFS_MM = 300.0
PLACE_SNAP_MM = 300.0
PLACE_SNAP_DEG = 90.0
PLACE_REQUIRE_GAP = True

# ===== S4 FINAL (last block wins) =====
PICK_MODE = 'any'
PICK_USE_DZ = False
PICK_MAX_OFFS_MM = 140.0
PICK_MAX_DZ_MM = 20.0
PICK_MAX_YAW_DEG = 30.0
PICK_CLEAR_MARGIN_MM = 40.0
PLACE_MAX_OFFS_MM = 300.0
PLACE_SNAP_MM = 300.0
PLACE_SNAP_DEG = 90.0
PLACE_REQUIRE_GAP = True
