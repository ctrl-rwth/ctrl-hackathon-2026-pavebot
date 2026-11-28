"""
Mock robot: behaves like PaveMain (rapid/PaveServer.mod + PaveStages.mod) on a TCP port,
so CV, plan and orchestrator can be tested without RobotStudio or the real arm.

    python tools/mock_robot.py                 # listens on 127.0.0.1:10250
    python tools/mock_robot.py --delay 0.5     # pretend each move takes 0.5 s

Mirrors the RAPID rules: same commands, same limits, same replies, one client at a time.
It also checks the stage ORDER (e.g. PICK only from the pick hover) and prints a warning,
which the real robot does not do: it would simply move.
"""
from __future__ import annotations

import argparse
import socket
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from pavebot import config as C          # noqa: E402
from pavebot import protocol as P        # noqa: E402

# Same values as rapid/PaveTeach.mod
RAPID_MAX_OFFS_PICK = 150.0
RAPID_MAX_OFFS_PLACE = 400.0
RAPID_MAX_DZ = 100.0
RAPID_MAX_YAW = 90.0


class MockRobot:
    def __init__(self, delay: float = 0.05, verbose: bool = True):
        self.delay = delay
        self.verbose = verbose
        self.pose = "CARRY"
        self.holding = False
        self.warnings: list[str] = []
        self.log: list[tuple[str, str]] = []

    def _warn(self, msg):
        self.warnings.append(msg)
        if self.verbose:
            print(f"[mock] WARNING: {msg}")

    def handle(self, line: str) -> str:
        try:
            cmd = P.parse_command(line)
        except P.ProtocolError:
            name = line.strip().replace(",", ";").split(";")[0].upper() or "EMPTY"
            return f"{name};1"
        name, v = cmd.name, cmd.values
        reply = None
        if name == "PING":
            reply = "PING;0"
        elif name == "POS":
            reply = "POS;0;0.0;0.0;0.0"
        elif name == "REF":
            reply = "REF;0;" + ";".join(f"{x:.1f}" for x in C.MOCK_REF)
        elif name == "NONE":
            reply = "NONE;0"
        elif name in ("CARRY", "HOME"):
            self._move("CARRY"); reply = f"{name};0"
        elif name == "HOVERPICK":
            self._move("HOVERPICK"); reply = "HOVERPICK;0"
        elif name == "HOVERPLACE":
            if not self.holding:
                self._warn("HOVERPLACE without a stone")
            self._move("HOVERPLACE"); reply = "HOVERPLACE;0"
        elif name in ("PICK", "PLACE"):
            reply = self._pick_place(name, v)
        else:
            reply = f"{name};9"
        return reply

    def _move(self, pose):
        if pose == "HOVERPLACE" and self.pose == "HOVERPICK":
            self._warn("HOVERPICK -> HOVERPLACE without CARRY (path not taught)")
        if pose == "HOVERPICK" and self.pose == "HOVERPLACE":
            self._warn("HOVERPLACE -> HOVERPICK without CARRY (path not taught)")
        time.sleep(self.delay)
        self.pose = pose

    def _pick_place(self, name, v):
        if len(v) == 3:                 # legacy dx;dy;yaw
            dx, dy, yaw = v; dz = 0.0
        elif len(v) == 4:
            dx, dy, dz, yaw = v
        else:
            return f"{name};1"
        lim = RAPID_MAX_OFFS_PICK if name == "PICK" else RAPID_MAX_OFFS_PLACE
        if abs(dx) > lim or abs(dy) > lim or abs(dz) > RAPID_MAX_DZ or abs(yaw) > RAPID_MAX_YAW:
            return f"{name};1"
        if name == "PICK":
            if self.pose != "HOVERPICK":
                self._warn(f"PICK from {self.pose} (should start at HOVERPICK)")
            if self.holding:
                self._warn("PICK while already holding a stone")
            time.sleep(self.delay * 3)
            self.holding, self.pose = True, "HOVERPICK"
        else:
            if self.pose != "HOVERPLACE":
                self._warn(f"PLACE from {self.pose} (should start at HOVERPLACE)")
            if not self.holding:
                self._warn("PLACE without a stone")
            time.sleep(self.delay * 3)
            self.holding, self.pose = False, "HOVERPLACE"
        return f"{name};0"


def serve(port: int = C.MOCK_PORT, host: str = "127.0.0.1", delay: float = 0.05,
          verbose: bool = True, ready: threading.Event | None = None,
          stop: threading.Event | None = None, robot: MockRobot | None = None):
    robot = robot or MockRobot(delay, verbose)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(1)
    srv.settimeout(0.5)
    if verbose:
        print(f"[mock] PaveMain mock listening on {host}:{port}")
    if ready:
        ready.set()
    try:
        while not (stop and stop.is_set()):
            try:
                conn, addr = srv.accept()
            except socket.timeout:
                continue
            if verbose:
                print(f"[mock] client connected: {addr}")
            conn.settimeout(0.5)
            with conn:
                while not (stop and stop.is_set()):
                    try:
                        data = conn.recv(256)
                    except socket.timeout:
                        continue
                    if not data:
                        if verbose:
                            print("[mock] client left, waiting")
                        break
                    line = data.decode("ascii", "replace")
                    reply = robot.handle(line)
                    robot.log.append((line.strip(), reply))
                    if verbose:
                        print(f"[mock] {line.strip():28s} -> {reply}")
                    conn.sendall((reply + "\n").encode("ascii"))
    finally:
        srv.close()
    return robot


def start_in_thread(port: int = C.MOCK_PORT, delay: float = 0.05, verbose: bool = True):
    """For run.py --robot mock and tests: returns (robot, stop_event, thread)."""
    robot = MockRobot(delay, verbose)
    ready, stop = threading.Event(), threading.Event()
    t = threading.Thread(target=serve, kwargs=dict(port=port, delay=delay, verbose=verbose,
                                                   ready=ready, stop=stop, robot=robot), daemon=True)
    t.start()
    if not ready.wait(5):
        raise RuntimeError("mock robot did not start")
    return robot, stop, t


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Mock PaveMain robot")
    ap.add_argument("--port", type=int, default=C.MOCK_PORT)
    ap.add_argument("--delay", type=float, default=0.05, help="seconds per move")
    a = ap.parse_args()
    try:
        serve(a.port, delay=a.delay)
    except KeyboardInterrupt:
        pass
