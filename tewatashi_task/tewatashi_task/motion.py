"""Arm motion through MoveIt only, with fixed safety settings.

Every trajectory goes through move_group (never straight to the controller),
because the ros2_control trajectory controller does not check joint limits.

Planner: Pilz PTP (deterministic; the plan fails instead of moving when a
collision is found on the path).

Start state: the current joint positions are sent WITHOUT velocities, after
waiting until the arm is still. pymoveit2 otherwise forwards the measured
/joint_states velocities, and Pilz rejects any start velocity above 1e-8 rad/s
("Trajectory Generator does not allow non-zero start velocity" ->
INVALID_ROBOT_STATE), which happens on the real robot because of sensor noise.

Scaling is always set explicitly. move_group treats a scaling factor of 0.0
(the default in a raw MotionPlanRequest, and in pymoveit2) as 1.0, i.e. full
speed (time_optimal_trajectory_generation.cpp, MoveIt 2 Humble). The 0.1
default in joint_limits.yaml is only applied by RViz / MoveGroupInterface.
"""

import math
import threading
import time

from moveit_msgs.msg import DisplayTrajectory, RobotState, RobotTrajectory
from pymoveit2 import MoveIt2, MoveIt2State
from sensor_msgs.msg import JointState

UR_JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# Project limits on top of MoveIt's own checks.
MAX_SCALING = 0.3

# Position limits (rad). Must match both joint_limits.yaml files.
# Rule: fixed reference +-180 deg for every joint (elbow: UR's own +-180 deg).
# reference = [-90, -90, -90, -90, 90, -180] deg.
JOINT_LIMITS = {
    "shoulder_pan_joint": (-4.71239, 1.57080),
    "shoulder_lift_joint": (-4.71239, 1.57080),
    "elbow_joint": (-3.14159, 3.14159),
    "wrist_1_joint": (-4.71239, 1.57080),
    "wrist_2_joint": (-1.57080, 4.71239),
    "wrist_3_joint": (-6.28318, 0.0),
}

# "Still" = every joint slower than this (rad/s).
STILL_VELOCITY = 0.01
STILL_TIMEOUT_SEC = 3.0


def limit_violations(names, positions):
    """Return a list of 'joint=value (min..max deg)' strings, empty if all OK."""
    out = []
    for name, value in zip(names, positions):
        low, high = JOINT_LIMITS[name]
        if not low <= value <= high:
            out.append(
                f"{name}={math.degrees(value):.1f} deg "
                f"(許容 {math.degrees(low):.0f}..{math.degrees(high):.0f} deg)"
            )
    return out


class MotionError(RuntimeError):
    pass


class Motion:
    def __init__(self, node, callback_group, velocity_scaling, acceleration_scaling):
        for name, value in (("velocity", velocity_scaling), ("acceleration", acceleration_scaling)):
            if not 0.0 < value <= MAX_SCALING:
                raise MotionError(
                    f"{name}_scaling={value} is outside (0, {MAX_SCALING}]. Refusing to start."
                )
        self._node = node
        self._moveit2 = MoveIt2(
            node=node,
            joint_names=UR_JOINTS,
            base_link_name="base_link",
            end_effector_name="tool0",
            group_name="ur_arm",
            callback_group=callback_group,
        )
        self._moveit2.pipeline_id = "pilz_industrial_motion_planner"
        self._moveit2.planner_id = "PTP"
        self._moveit2.max_velocity = velocity_scaling
        self._moveit2.max_acceleration = acceleration_scaling
        self._moveit2.allowed_planning_time = 5.0
        self._moveit2.num_planning_attempts = 1

        self._display_pub = node.create_publisher(DisplayTrajectory, "/display_planned_path", 1)
        self._lock = threading.Lock()
        self._last_joint_state = None
        node.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10, callback_group=callback_group
        )

    def _on_joint_state(self, msg):
        with self._lock:
            self._last_joint_state = msg

    def current_joint_state(self):
        with self._lock:
            return self._last_joint_state

    def plan_to_joints(self, joint_positions, *, skip_if_reached=False):
        """Plan a PTP motion. Return None only when an allowed skip matches all six joints."""
        if len(joint_positions) != len(UR_JOINTS):
            raise MotionError(f"expected {len(UR_JOINTS)} joint values, got {len(joint_positions)}")
        bad = limit_violations(UR_JOINTS, joint_positions)
        if bad:
            raise MotionError("目標姿勢が関節範囲外: " + ", ".join(bad))
        start = self._still_positions()
        bad = limit_violations(UR_JOINTS, start)
        if bad:
            raise MotionError(
                "現在の姿勢が関節範囲外: " + ", ".join(bad)
                + "。ティーチペンダントで範囲内に動かしてください"
            )

        # Compare unwrapped angles after checking both sets of joint limits.
        if skip_if_reached and all(
            abs(actual - target) <= 0.001 for actual, target in zip(start, joint_positions)
        ):
            return None

        trajectory = self._moveit2.plan(
            joint_positions=list(joint_positions),
            joint_names=UR_JOINTS,
            start_joint_state=start,  # positions only, no velocities
            timeout_sec=15.0,
        )
        if trajectory is None or not trajectory.points:
            raise MotionError(
                f"planning failed ({self._moveit2.last_failure() or 'no trajectory'})"
            )
        self._show(trajectory)
        return trajectory

    def _still_positions(self):
        """Wait until the arm is still; return its joint positions (UR_JOINTS order)."""
        deadline = time.monotonic() + STILL_TIMEOUT_SEC
        while True:
            msg = self.current_joint_state()
            if msg is None:
                raise MotionError("no /joint_states received yet (is the driver running?)")
            index = {n: i for i, n in enumerate(msg.name)}
            missing = [n for n in UR_JOINTS if n not in index]
            if missing:
                raise MotionError(f"/joint_states has no {missing}")
            positions = [msg.position[index[n]] for n in UR_JOINTS]
            moving = len(msg.velocity) == len(msg.name) and any(
                abs(msg.velocity[index[n]]) > STILL_VELOCITY for n in UR_JOINTS
            )
            if not moving:
                return positions
            if time.monotonic() > deadline:
                raise MotionError("ロボットが静止しないため計画できません")
            time.sleep(0.05)

    def _show(self, trajectory):
        """Draw the plan in RViz (MotionPlanning > Planned Path)."""
        msg = DisplayTrajectory()
        start = RobotState()
        start.joint_state = self.current_joint_state()
        msg.trajectory_start = start
        msg.trajectory = [RobotTrajectory(joint_trajectory=trajectory)]
        self._display_pub.publish(msg)

    def execute(self, trajectory, is_canceled):
        """Execute a planned trajectory and block until it ends.

        Returns True on success, False if canceled. Raises MotionError on failure.
        """
        if not self._moveit2.execute(trajectory):
            raise MotionError("execution was not accepted by move_group")
        duration = trajectory.points[-1].time_from_start
        deadline = time.monotonic() + duration.sec + duration.nanosec * 1e-9 + 10.0
        while time.monotonic() < deadline:
            if is_canceled():
                self.stop()
                return False
            if self._moveit2.query_state() == MoveIt2State.IDLE:
                # Finished: returns the stored outcome of the last motion.
                if self._moveit2.wait_until_executed(timeout_sec=0.0):
                    return True
                error = self._moveit2.get_last_execution_error_code()
                raise MotionError(
                    f"execution failed (MoveIt error code {getattr(error, 'val', '?')})"
                )
            time.sleep(0.05)
        self.stop()
        raise MotionError("execution took far longer than planned; stopped")

    def stop(self):
        """Ask move_group to stop the running trajectory (software stop)."""
        self._moveit2.cancel_execution()
        self._moveit2.stop_all_trajectory_execution()
