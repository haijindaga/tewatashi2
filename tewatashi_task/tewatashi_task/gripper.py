"""Single Robotiq URCap, shared by manual checks and the optional ROS action.

Wire protocol: ur_rtde Robotiq guide, option 3. Use one combined SET like
FZI's robotiq_2f_urcap_adapter, but no automatic activation or calibration.
"""

import argparse
import ipaddress
import socket
import sys
import time
from contextlib import contextmanager


PORT = 63352
IO_TIMEOUT = 1.0
MOVE_TIMEOUT = 10.0
LIMITS = {"POS": 255, "STA": 3, "FLT": 255, "GTO": 1, "PRE": 255, "OBJ": 3}


class GripperError(RuntimeError):
    pass


class MotionCanceled(GripperError):
    """Canceled before sending, or after confirming GTO cleared."""


@contextmanager
def connect(ip):
    with socket.create_connection((str(ip), PORT), timeout=IO_TIMEOUT) as sock:
        with sock.makefile("rb") as stream:
            yield Gripper(sock, stream)


class Gripper:
    def __init__(self, sock, stream):
        self.sock = sock
        self.stream = stream
        self.deadline = None

    def get(self, name):
        if self.deadline is not None:
            remaining = self.deadline - time.monotonic()
            if remaining <= 0:
                raise GripperError("Motion not confirmed: deadline expired")
            self.sock.settimeout(min(IO_TIMEOUT, remaining))
        self.sock.sendall(f"GET {name}\n".encode("ascii"))
        line = self.stream.readline(32)
        if line in (b"\n", b"\r\n"):  # optional line ending following ack
            line = self.stream.readline(32)
        fields = line.split()
        if (not line.endswith(b"\n") or len(fields) != 2
                or fields[0] != name.encode("ascii") or not fields[1].isdigit()
                or int(fields[1]) > LIMITS[name]):
            raise GripperError(f"GET {name}: unexpected reply {line!r}")
        return int(fields[1])

    def set(self, command):
        self.sock.sendall(f"SET {command}\n".encode("ascii"))
        if self.stream.read(3) != b"ack":
            raise GripperError(f"No ack for SET {command}")

    def status(self):
        return {name: self.get(name) for name in LIMITS}


def check_ready(state):
    if state["FLT"] or state["STA"] != 3:
        raise GripperError(f"Check fault/activation on pendant: {state}")


def stop(ip):
    # A timed-out stream may contain a late reply. Do not reuse it for stop.
    with connect(ip) as grip:
        grip.set("GTO 0")
        for _ in range(10):
            if grip.get("GTO") == 0:
                return
            time.sleep(0.05)
        raise GripperError("GTO did not clear")


def move(ip, target, *, canceled=lambda: False, feedback=None):
    """One motion, with no reconnect/retry except for a separate stop request."""
    if type(target) is not int or not 0 <= target <= 255:
        raise ValueError("Position outside 0..255")
    if canceled():
        raise MotionCanceled("Canceled before connection")
    with connect(ip) as grip:
        before = grip.status()
        check_ready(before)
        if before["GTO"] and before["OBJ"] == 0:
            raise GripperError("Gripper already moving")
        closing = target > before["POS"]
        if canceled():
            raise MotionCanceled("Canceled before motion")
        try:
            # Minimum speed/force settings for commissioning. Never retry a move.
            grip.set(f"POS {target} SPE 0 FOR 0 GTO 1")
            grip.deadline = time.monotonic() + MOVE_TIMEOUT
            previous = None
            accepted = False
            state = before
            while time.monotonic() < grip.deadline:
                time.sleep(0.05)
                if canceled():
                    raise MotionCanceled("Motion canceled")
                state = grip.status()
                check_ready(state)
                if state["PRE"] != target or not state["GTO"]:
                    if accepted:
                        raise GripperError(f"Motion interrupted or superseded: {state}")
                    continue
                accepted = True
                if feedback is not None:
                    feedback(state)
                if canceled():
                    raise MotionCanceled("Motion canceled")
                obj = state["OBJ"]
                # Require two consistent terminal samples after the request echo.
                if obj and obj == previous:
                    if obj == 3:
                        if abs(state["POS"] - target) <= 3:
                            return "target reached", state
                    if obj == (2 if closing else 1):
                        return "contact before target", state
                previous = obj
            raise GripperError(f"Motion not confirmed: {state}")
        except (KeyboardInterrupt, Exception):
            try:
                stop(ip)
                print("Stop requested, GTO=0 confirmed. Check gripper.", file=sys.stderr)
            except (OSError, GripperError, KeyboardInterrupt) as exc:
                raise GripperError(
                    f"STOP UNCONFIRMED: {exc}. Check hardware immediately."
                ) from exc
            raise


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("command", choices=("status", "open", "close", "stop"))
    parser.add_argument("--ip", type=ipaddress.IPv4Address, required=True)
    parser.add_argument("--execute", action="store_true", help="allow a real SET command")
    args = parser.parse_args(argv)
    if args.command != "status" and not args.execute:
        parser.error("Hardware commands require --execute")
    try:
        if args.command == "status":
            with connect(args.ip) as grip:
                print(grip.status())
        elif args.command == "stop":
            stop(args.ip)
            print("GTO=0 confirmed")
        else:
            result, state = move(args.ip, 0 if args.command == "open" else 255)
            print(result, state)
            if result != "target reached":
                return 2
    except KeyboardInterrupt:
        return 130
    except (OSError, GripperError) as exc:
        print(f"Gripper {args.ip}:{PORT}: {exc}", file=sys.stderr)
        return 1
    return 0
