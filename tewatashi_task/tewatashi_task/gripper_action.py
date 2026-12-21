"""Opt-in Robotiq URCap bridge for Humble control_msgs/GripperCommand."""

import argparse
from dataclasses import dataclass
import ipaddress
import math
import threading

from . import gripper


@dataclass(frozen=True)
class Travel:
    """Linear gap estimate from manually observed empty-gripper endpoints."""

    opened: int
    closed: int
    width: float = 0.085

    def __post_init__(self):
        if not 0 <= self.opened < self.closed <= 255 or not 0 < self.width <= 0.085:
            raise ValueError("Require 0 <= open-pos < closed-pos <= 255 and 0 < width <= 0.085 m")

    def position(self, gap):
        if not 0 <= gap <= self.width:
            raise ValueError("Gap outside calibrated stroke")
        return round(self.closed - gap / self.width * (self.closed - self.opened))

    def gap(self, pos):
        fraction = (self.closed - pos) / (self.closed - self.opened)
        return self.width * min(1.0, max(0.0, fraction))


class Controller:
    """One active command. No queuing or preemption by a second goal."""

    def __init__(self, ip, travel):
        self.ip = ip
        self.travel = travel
        self.busy = threading.Lock()
        self.shutdown = threading.Event()

    def available(self, command):
        # 0 means use the fixed commissioning setting. No Newton calibration.
        return (not self.shutdown.is_set() and command.max_effort == 0.0
                and 0 <= command.position <= self.travel.width
                and not self.busy.locked())

    def accepted(self, goal):
        # Goal requests share the node's mutually exclusive callback group.
        # Reserve only after rclpy has successfully sent its acceptance.
        self.busy.acquire()
        try:
            goal.execute()
        except Exception:
            self.busy.release()
            raise

    def execute(self, goal, action, logger):
        result = action.Result()
        result.position = result.effort = math.nan

        def feedback(state):
            result.position = self.travel.gap(state["POS"])
            msg = action.Feedback()
            msg.position = result.position
            msg.effort = math.nan  # No measured force is available over this interface.
            goal.publish_feedback(msg)

        def canceled():
            return self.shutdown.is_set() or goal.is_cancel_requested

        try:
            target = self.travel.position(goal.request.command.position)
            outcome, state = gripper.move(self.ip, target, canceled=canceled, feedback=feedback)
            result.reached_goal = outcome == "target reached"
            result.stalled = state["OBJ"] in (1, 2)
            if goal.is_cancel_requested:
                goal.canceled()
            elif result.reached_goal:
                goal.succeed()
            else:
                logger.warning(f"Stopped on contact, retention unverified: {state}")
                goal.abort()
        except gripper.MotionCanceled:
            if goal.is_cancel_requested:
                goal.canceled()
            else:
                goal.abort()
        except Exception as exc:
            logger.error(f"Gripper action failed: {exc}")
            goal.abort()
        finally:
            self.busy.release()
        return result


def serve(node, controller):
    from control_msgs.action import GripperCommand
    from rclpy.action import ActionServer, CancelResponse, GoalResponse

    def accept(request):
        if controller.available(request.command):
            return GoalResponse.ACCEPT
        node.get_logger().warning("Rejected gripper goal: busy, invalid gap or unsupported effort")
        return GoalResponse.REJECT

    return ActionServer(
        node, GripperCommand, "~/gripper_cmd",
        execute_callback=lambda goal: controller.execute(goal, GripperCommand, node.get_logger()),
        goal_callback=accept,
        handle_accepted_callback=controller.accepted,
        cancel_callback=lambda goal: CancelResponse.ACCEPT,
    )


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    from rclpy.utilities import remove_ros_args

    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--ip", required=True, type=ipaddress.IPv4Address)
    parser.add_argument("--open-pos", required=True, type=int)
    parser.add_argument("--closed-pos", required=True, type=int)
    parser.add_argument("--width", type=float, default=0.085, help="full opening in metres")
    parser.add_argument("--execute", action="store_true", required=True,
                        help="allow ROS action goals to operate the real gripper")
    args = parser.parse_args(remove_ros_args()[1:])
    try:
        travel = Travel(args.open_pos, args.closed_pos, args.width)
    except ValueError as exc:
        parser.error(str(exc))
    controller = Controller(args.ip, travel)
    rclpy.init()
    node = rclpy.create_node("tewatashi_gripper")
    node.context.on_shutdown(controller.shutdown.set)
    server = serve(node, controller)
    # Keep the executor available for cancel requests during blocking socket I/O.
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    node.get_logger().warning(f"Real URCap action enabled at {args.ip}. No auto-activation.")
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        controller.shutdown.set()
        executor.shutdown()
        # Humble's executor can return before an execute callback finishes.
        # A queued goal may never be dispatched if shutdown wins the race.
        if not controller.busy.acquire(timeout=gripper.MOVE_TIMEOUT + 5):
            print("Gripper shutdown incomplete. Check hardware immediately.")
            return 1
        server.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
