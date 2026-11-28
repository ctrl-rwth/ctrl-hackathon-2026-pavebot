"""
Socket client for PaveMain (RAPID server in PaveServer.mod).

Only run.py (or a test tool) should own an Arm: the robot accepts ONE client at a time.

    from pavebot.arm import Arm
    with Arm("sim") as arm:
        arm.ping()
        arm.hover_pick()
        arm.pick(0, 0, 0, 0)
"""
from __future__ import annotations

import socket
import time

from . import config as C
from . import protocol as P


class RobotError(RuntimeError):
    """Robot answered with status != 0, or the link broke."""


class Arm:
    def __init__(self, target: str = "sim", port: int | None = None,
                 timeout: float = C.SOCKET_TIMEOUT_S, on_event=None):
        """target: 'real' | 'sim' | 'mock' | an IP address."""
        self.host = C.ROBOT_HOSTS.get(target, target)
        self.port = port if port is not None else (C.MOCK_PORT if target == "mock" else C.ROBOT_PORT)
        self.timeout = timeout
        self.on_event = on_event          # callback(direction, line, seconds) for logging
        self.sock = None
        self._buf = b""

    # ---------------------------------------------------------------- connection
    def connect(self) -> "Arm":
        self.sock = socket.create_connection((self.host, self.port), timeout=10.0)
        self.sock.settimeout(self.timeout)
        return self

    def close(self) -> None:
        if self.sock:
            try:
                self.sock.close()
            finally:
                self.sock = None

    def __enter__(self):
        return self.connect()

    def __exit__(self, *exc):
        self.close()

    # ---------------------------------------------------------------- core
    def send(self, cmd: P.Command, expect_ok: bool = True) -> P.Reply:
        if self.sock is None:
            raise RobotError("not connected")
        line = cmd.encode()
        t0 = time.time()
        if self.on_event:
            self.on_event("tx", line, 0.0)
        self.sock.sendall(line.encode("ascii"))     # no terminator: RAPID receives the whole string
        try:
            while b"\n" not in self._buf:
                chunk = self.sock.recv(1024)
                if not chunk:
                    raise RobotError("robot closed the connection (program stopped? check the pendant)")
                self._buf += chunk
        except socket.timeout as e:
            raise RobotError(f"no reply to {line!r} within {self.timeout:.0f} s "
                             "(robot stopped with an error? check the pendant)") from e
        raw, self._buf = self._buf.split(b"\n", 1)
        reply = P.parse_reply(raw.decode("ascii", "replace"))
        if self.on_event:
            self.on_event("rx", reply.raw, time.time() - t0)
        if expect_ok and not reply.ok:
            raise RobotError(f"{line!r} -> {reply.raw!r} ({reply.text})")
        return reply

    # ---------------------------------------------------------------- shortcuts
    def ping(self): return self.send(P.ping())
    def hover_pick(self): return self.send(P.hover_pick())
    def carry(self): return self.send(P.carry())
    def hover_place(self): return self.send(P.hover_place())
    def none(self): return self.send(P.none())

    def pick(self, dx=0.0, dy=0.0, dz=0.0, yaw=0.0):
        return self.send(P.pick(dx, dy, dz, yaw))

    def place(self, dx=0.0, dy=0.0, dz=0.0, yaw=0.0):
        return self.send(P.place(dx, dy, dz, yaw))

    def ref(self) -> dict:
        """Taught contact positions (flange, base frame, mm)."""
        r = self.send(P.ref())
        if len(r.values) != 6:
            raise RobotError(f"REF reply needs 6 values: {r.raw!r}")
        return {"pick": r.values[0:3], "place": r.values[3:6]}

    def pos(self) -> tuple:
        return self.send(P.pos()).values
