"""Replay-only YASMIN state. Only calls GetMotionPlan, never ExecuteTrajectory."""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.msg import (Constraints, DisplayTrajectory, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import GetMotionPlan
from rclpy.qos import DurabilityPolicy, QoSProfile
from shape_msgs.msg import SolidPrimitive
from visualization_msgs.msg import Marker, MarkerArray
from yasmin import State

from tewatashi_perception.grasp_utils import gripper_lines, matrix_to_pose7, pose7_to_matrix
from tewatashi_task.motion import MotionError, UR_JOINTS, limit_violations
from tewatashi_task.pick_plan import highest_score, plan_candidate
from tewatashi_task.states import ABORTED, CANCELED, SUCCEEDED


def row(candidate):
    stamped = candidate.pose
    p, q = stamped.pose.position, stamped.pose.orientation
    return stamped.header.frame_id, candidate.confidence, [p.x, p.y, p.z, q.x, q.y, q.z, q.w]


def pose(matrix):
    x, y, z, i, j, k, w = matrix_to_pose7(matrix)
    return Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion(x=i, y=j, z=k, w=w))


def request(planner, start, target):
    req = GetMotionPlan.Request()
    plan = req.motion_plan_request
    plan.group_name = "ur_arm"
    plan.pipeline_id = "pilz_industrial_motion_planner"
    plan.planner_id = planner
    plan.allowed_planning_time = 3.0
    plan.num_planning_attempts = 1
    plan.max_velocity_scaling_factor = 0.1
    plan.max_acceleration_scaling_factor = 0.1
    plan.start_state.joint_state.name = UR_JOINTS
    plan.start_state.joint_state.position = start
    pc = PositionConstraint(link_name="tool0", weight=1.0)
    oc = OrientationConstraint(link_name="tool0", weight=1.0)
    pc.header.frame_id = oc.header.frame_id = "base_link"
    goal = pose(target)
    pc.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])]
    pc.constraint_region.primitive_poses = [Pose(position=goal.position, orientation=Quaternion(w=1.0))]
    oc.orientation = goal.orientation
    oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = 0.001
    plan.goal_constraints = [Constraints(position_constraints=[pc], orientation_constraints=[oc])]
    return req


def endpoint(trajectory, start):
    jt = trajectory.joint_trajectory
    names = list(jt.joint_names)
    if not jt.points or sorted(names) != sorted(UR_JOINTS):
        raise ValueError("empty or incomplete trajectory")
    for point in jt.points:
        if len(point.positions) != len(names) or limit_violations(names, point.positions):
            raise ValueError("invalid joint positions")
    indices = [names.index(name) for name in UR_JOINTS]
    if any(abs(jt.points[0].positions[i] - q) > 0.001 for i, q in zip(indices, start)):
        raise ValueError("discontinuous start")
    return [jt.points[-1].positions[i] for i in indices]


class PickPreview(State):
    def __init__(self, node):
        super().__init__([SUCCEEDED, ABORTED, CANCELED])
        self.set_description("Replay: plan only, no gripper or arm commands")
        self.node = node
        # Approximate URDF TCP depth minus GraspGenX viewer fallback depth.
        offset = node.declare_parameter("preview_tool_to_grasp",
                                        [0.0, 0.0, 0.105, 0.0, 0.0, 0.0, 1.0]).value
        if not np.isfinite(offset).all():
            raise ValueError("invalid preview offset")
        self.offset = pose7_to_matrix(offset)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.markers = node.create_publisher(MarkerArray, "~/pick_preview", qos)
        self.display = node.create_publisher(DisplayTrajectory, "/display_planned_path", 1)

    def clear(self):
        self.markers.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))

    def _plan(self, planner, start, target):
        if self.is_canceled() or not rclpy.ok():
            raise InterruptedError
        client = self.node._plan_client
        future = client.call_async(request(planner, start, target))
        deadline = time.monotonic() + 8.0
        while not future.done():
            if self.is_canceled() or not rclpy.ok():
                future.cancel()
                raise InterruptedError
            if time.monotonic() >= deadline:
                future.cancel()
                raise MotionError("MoveIt 応答待ち時間切れ")
            time.sleep(0.05)
        result = future.result().motion_plan_response
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise ValueError(f"MoveIt {result.error_code.val}")
        return endpoint(result.trajectory, start), result.trajectory

    def execute(self, blackboard):
        node = self.node
        if node.get_parameter("grasp.gripper_name").value not in ("", "robotiq_2f_85"):
            node.add_log("プレビューは 2F-85 専用です", error=True)
            return ABORTED
        chosen = highest_score(map(row, node.grasp_candidates))
        try:
            if chosen is None:
                raise MotionError("base_link の有効な候補がありません")
            node.add_log(f"最高スコア #{chosen.index} のみ録画・仮寸法で計画（実行なし）")
            if not node._plan_client.wait_for_service(timeout_sec=3.0):
                raise MotionError("MoveIt の plan_kinematic_path が見つかりません")
            start = node.motion.still_positions()
            if limit_violations(UR_JOINTS, start):
                raise MotionError("録画開始姿勢が関節制限外です")
            trajectories = plan_candidate(chosen, start, self.offset, self._plan, node.add_log)
            if self.is_canceled():
                return CANCELED
            if trajectories is None:
                raise MotionError("最高スコアの候補で計画失敗。次の候補は試しません")
            msg = DisplayTrajectory(trajectory=trajectories)
            msg.trajectory_start.joint_state.name = UR_JOINTS
            msg.trajectory_start.joint_state.position = start
            self.display.publish(msg)
            self._draw(chosen)
            return SUCCEEDED
        except InterruptedError:
            return CANCELED
        except MotionError as exc:
            node.add_log(str(exc), error=True)
            return ABORTED

    def _draw(self, chosen):
        markers = []
        for i, (_, _, target) in enumerate(chosen.stages(self.offset)):
            m = Marker(ns="pick", id=i, type=Marker.LINE_LIST)
            m.header.frame_id = "base_link"
            m.pose = pose(target @ self.offset)
            m.scale.x = 0.005
            m.color.r, m.color.g, m.color.b = [(0., 1., 1.), (1., 0., 1.), (1., 1., 0.)][i]
            m.color.a = 1.0
            m.points = [Point(x=x, y=y, z=z) for pair in gripper_lines(0.14) for x, y, z in pair]
            markers.append(m)
        self.markers.publish(MarkerArray(markers=markers))
