"""Loopback-only URCap protocol tests. No ROS or robot required."""

import contextlib
import importlib.util
import io
import math
import socketserver
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from uuid import uuid4

from tewatashi_task import gripper
from tewatashi_task.gripper_action import Controller, Travel, serve


class FakeCap(socketserver.StreamRequestHandler):
    def handle(self):
        s = self.server
        for raw in self.rfile:
            command = raw.decode().strip()
            s.log.append(command)
            fields = command.split()
            if fields[0] == "GET":
                key = fields[1]
                self.wfile.write(f"{key} {s.reg[key]}\n".encode())
            elif command == "SET GTO 0":
                if s.stop_error:
                    self.wfile.write(b"nak")
                    return
                s.reg["GTO"] = 0
                self.wfile.write(b"ack")
            elif fields[:2] == ["SET", "POS"]:
                target = int(fields[2])
                s.reg.update(PRE=target, GTO=1, POS=target, OBJ=3)
                s.reg.update(s.after)
                if s.disconnect:
                    return
                self.wfile.write(b"a")
                self.wfile.write(b"ck\n")


class Loopback(unittest.TestCase):
    def setUp(self):
        server = socketserver.ThreadingTCPServer(("127.0.0.1", 0), FakeCap)
        server.log = []
        server.reg = dict(POS=230, STA=3, FLT=0, GTO=1, PRE=230, OBJ=3)
        server.after = {}
        server.disconnect = False
        server.stop_error = False
        self.server = server
        thread = threading.Thread(target=server.serve_forever, args=(0.01,), daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        port = patch.object(gripper, "PORT", server.server_address[1])
        port.start()
        self.addCleanup(port.stop)


class TestGripper(Loopback):
    def invoke(self, *args):
        output = io.StringIO()
        with contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            code = gripper.main(["--ip", "127.0.0.1", *args])
        self.output = output.getvalue()
        self.commands = [c for c in self.server.log if c.startswith("SET")]
        return code

    def test_status_only_reads(self):
        self.assertEqual(self.invoke("status"), 0)
        self.assertIn("230", self.output)
        self.assertEqual(self.commands, [])

    def test_requires_explicit_execution(self):
        for action in ("open", "close", "stop"):
            with self.assertRaises(SystemExit):
                self.invoke(action)
        self.assertFalse(self.server.log)

    def test_reject_before_motion(self):
        for state in (dict(STA=1), dict(FLT=14), dict(OBJ=0), dict(POS="?"), dict(POS=256)):
            with patch.dict(self.server.reg, state):
                self.assertEqual(self.invoke("close", "--execute"), 1)
                self.assertEqual(self.commands, [])

    def test_open_close_stop(self):
        for command in ("open", "close", "stop"):
            self.assertEqual(self.invoke(command, "--execute"), 0, self.output)
        self.assertEqual(self.commands, [
            "SET POS 0 SPE 0 FOR 0 GTO 1",
            "SET POS 255 SPE 0 FOR 0 GTO 1",
            "SET GTO 0",
        ])

    def test_contact_is_not_full_travel(self):
        self.server.after.update(POS=240, OBJ=2)
        self.assertEqual(self.invoke("close", "--execute"), 2)
        self.assertIn("contact", self.output)

    def test_lost_ack_never_replays_motion(self):
        self.server.disconnect = True
        self.assertEqual(self.invoke("open", "--execute"), 1)
        self.assertEqual(self.commands, ["SET POS 0 SPE 0 FOR 0 GTO 1", "SET GTO 0"])

    def test_fault_during_motion(self):
        self.server.after.update(FLT=14)
        self.assertEqual(self.invoke("open", "--execute"), 1)
        self.assertEqual(self.commands[-1], "SET GTO 0")

    def test_stale_request_times_out(self):
        self.server.after.update(PRE=230)
        with patch.object(gripper, "MOVE_TIMEOUT", 0.25):
            self.assertEqual(self.invoke("open", "--execute"), 1)
        self.assertIn("Motion not confirmed", self.output)
        self.assertEqual(self.commands[-1], "SET GTO 0")

    def test_interrupt_attempts_stop(self):
        with patch.object(gripper.time, "sleep", side_effect=KeyboardInterrupt):
            self.assertEqual(self.invoke("open", "--execute"), 130)
        self.assertEqual(self.commands[-1], "SET GTO 0")

    def test_stop_failure_is_not_reported_as_canceled(self):
        self.server.stop_error = True
        self.server.disconnect = True
        self.assertEqual(self.invoke("open", "--execute"), 1)
        self.assertIn("STOP UNCONFIRMED", self.output)


class TestActionLogic(Loopback):
    def setUp(self):
        super().setUp()
        self.controller = Controller("127.0.0.1", Travel(4, 230))
        self.goal = Mock(is_cancel_requested=False)
        self.command = SimpleNamespace(position=0.085, max_effort=0.0)
        self.goal.request.command = self.command

    def execute(self):
        self.assertTrue(self.controller.available(self.command))
        self.controller.accepted(self.goal)
        self.assertFalse(self.controller.available(self.command))
        msg = SimpleNamespace(Result=SimpleNamespace, Feedback=SimpleNamespace)
        result = self.controller.execute(self.goal, msg, Mock())
        self.assertFalse(self.controller.busy.locked())
        return result

    def test_conversion(self):
        travel = self.controller.travel
        self.assertEqual(travel.position(0.0), 230)
        self.assertEqual(travel.position(0.085), 4)
        self.assertEqual(travel.position(0.0425), 117)
        for bad in [(-1, 250), (0, 256), (250, 10), (1, 1)]:
            with self.assertRaises(ValueError):
                Travel(*bad)

    def test_reject_unsupported_goals(self):
        for gap, effort in [(math.nan, 0), (-0.001, 0), (0.09, 0), (0, 5), (0, math.nan)]:
            self.command.position, self.command.max_effort = gap, effort
            self.assertFalse(self.controller.available(self.command))
        self.assertFalse(self.server.log)

    def test_feedback_and_result(self):
        result = self.execute()
        self.goal.succeed.assert_called_once()
        self.assertTrue(result.reached_goal)
        self.assertFalse(result.stalled)
        self.assertAlmostEqual(result.position, 0.085)
        self.assertTrue(math.isnan(result.effort))
        self.goal.publish_feedback.assert_called()
        self.assertIn("SET POS 4 SPE 0 FOR 0 GTO 1", self.server.log)

    def test_contact_is_not_position_success(self):
        self.server.after.update(POS=90, OBJ=1)
        result = self.execute()
        self.goal.abort.assert_called_once()
        self.assertTrue(result.stalled)
        self.assertFalse(result.reached_goal)

    def test_cancel_before_motion(self):
        self.goal.is_cancel_requested = True
        self.execute()
        self.goal.canceled.assert_called_once()
        self.assertFalse(self.server.log)

    def test_cancel_in_motion(self):
        self.server.after.update(OBJ=0)
        self.goal.publish_feedback.side_effect = lambda _: setattr(
            self.goal, "is_cancel_requested", True)
        with contextlib.redirect_stderr(io.StringIO()):
            self.execute()
        self.goal.canceled.assert_called_once()
        self.assertEqual(self.server.reg["GTO"], 0)

    def test_shutdown_in_motion(self):
        self.server.after.update(OBJ=0)
        self.goal.publish_feedback.side_effect = lambda _: self.controller.shutdown.set()
        with contextlib.redirect_stderr(io.StringIO()):
            self.execute()
        self.goal.abort.assert_called_once()
        self.assertEqual(self.server.reg["GTO"], 0)
        self.assertFalse(self.controller.available(self.command))


@unittest.skipUnless(importlib.util.find_spec("rclpy"), "requires ROS 2 Humble")
class TestROSAction(Loopback):
    """Real ROS middleware, random private action name, loopback URCap only."""

    def test_action_round_trip(self):
        import rclpy
        from control_msgs.action import GripperCommand
        from rclpy.action import ActionClient
        from rclpy.executors import MultiThreadedExecutor

        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        name = "test_gripper_" + uuid4().hex
        node = rclpy.create_node(name)
        self.addCleanup(node.destroy_node)
        controller = Controller("127.0.0.1", Travel(4, 230))
        server = serve(node, controller)
        self.addCleanup(server.destroy)
        client = ActionClient(node, GripperCommand, "/" + name + "/gripper_cmd")
        self.addCleanup(client.destroy)
        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(node)
        self.addCleanup(executor.shutdown)
        self.addCleanup(controller.shutdown.set)

        def wait(future):
            executor.spin_until_future_complete(future, timeout_sec=5.0)
            self.assertTrue(future.done())
            return future.result()

        self.assertTrue(client.wait_for_server(timeout_sec=5.0))
        self.assertFalse(self.server.log)
        goal = GripperCommand.Goal()
        goal.command.position = 0.085
        handle = wait(client.send_goal_async(goal))
        self.assertTrue(handle.accepted)
        result = wait(handle.get_result_async()).result
        self.assertTrue(result.reached_goal)
        self.assertAlmostEqual(result.position, 0.085)

        self.server.after.update(OBJ=0)
        goal.command.position = 0.0
        handle = wait(client.send_goal_async(goal))
        self.assertTrue(handle.accepted)
        self.assertFalse(wait(client.send_goal_async(goal)).accepted)
        self.assertTrue(wait(handle.cancel_goal_async()).goals_canceling)
        from action_msgs.msg import GoalStatus
        self.assertEqual(wait(handle.get_result_async()).status, GoalStatus.STATUS_CANCELED)
