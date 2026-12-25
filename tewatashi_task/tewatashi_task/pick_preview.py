"""Plan-only YASMIN state. Only calls GetMotionPlan, never ExecuteTrajectory."""
from pathlib import Path
import subprocess
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.time import Time
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformException, TransformListener
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.msg import (Constraints, DisplayTrajectory, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import GetMotionPlan
from rclpy.qos import DurabilityPolicy, QoSProfile
from shape_msgs.msg import SolidPrimitive
from visualization_msgs.msg import Marker, MarkerArray
from yasmin import State

from tewatashi_perception.grasp_utils import gripper_lines, matrix_to_pose7, pose7_to_matrix
from tewatashi_perception.scene_filter import background, run_filter, to_camera
from tewatashi_task.motion import MotionError, UR_JOINTS, limit_violations
from tewatashi_task.pick_plan import PickPath, filter_candidates, select_best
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


class PreviewStage(State):
    def __init__(self, preview, stage):
        super().__init__([SUCCEEDED, ABORTED, CANCELED])
        self.preview = preview
        self.stage = stage
        self.set_description(f"Preview {stage} (no motion)")

    def execute(self, blackboard):
        try:
            self.preview.run(self.stage, self.is_canceled, blackboard)
            return CANCELED if self.is_canceled() else SUCCEEDED
        except InterruptedError:
            return CANCELED
        except (MotionError, ValueError, OSError, KeyError, RuntimeError,
                TransformException, subprocess.SubprocessError) as exc:
            self.preview.node.add_log(f"{self.stage} 失敗: {exc}", error=True)
            return ABORTED


class PickPreview:
    def __init__(self, node):
        self.last_display = None
        self.node = node
        # Approximate URDF TCP depth minus GraspGenX viewer fallback depth.
        offset = node.declare_parameter("preview_tool_to_grasp",
                                        [0.0, 0.0, 0.105, 0.0, 0.0, 0.0, 1.0]).value
        if not np.isfinite(offset).all():
            raise ValueError("invalid preview offset")
        self.offset = pose7_to_matrix(offset)
        self.root = Path(node.declare_parameter("preview_graspgenx_root", "~/GraspGenX")
                         .value).expanduser().resolve()
        config = Path(get_package_share_directory("tewatashi_perception")) / "config"
        cloud = yaml.safe_load((config / "masked_point_cloud.yaml").read_text(encoding="utf-8"))
        params = cloud["masked_point_cloud"]["ros__parameters"]
        self.limits = (params["min_depth_m"], params["max_depth_m"])
        # Keep the capture-time transform across the two inference stages.
        self.buffer = Buffer(cache_time=Duration(seconds=360.0))
        model = yaml.safe_load((config / "graspgenx.yaml").read_text(encoding="utf-8"))
        settings = model["graspgenx_generate_grasp_node"]["ros__parameters"]
        self.compatible = (settings["grasp_pose_tool"] == [0, 0, 0, 0, 0, 0, 1]
                           and settings["default_gripper_name"] == "robotiq_2f_85")
        self.listener = TransformListener(self.buffer, node)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.markers = node.create_publisher(MarkerArray, "~/pick_preview", qos)
        self.display = node.create_publisher(DisplayTrajectory, "/display_planned_path", 1)

    def clear(self):
        self.last_display = None
        self.candidates = self.keep = self.chosen = self.path = None
        self.markers.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))

    def _plan(self, planner, start, target, canceled):
        if canceled() or not rclpy.ok():
            raise InterruptedError
        client = self.node._plan_client
        future = client.call_async(request(planner, start, target))
        deadline = time.monotonic() + 8.0
        while not future.done():
            if canceled() or not rclpy.ok():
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

    def _collision_check(self, poses):
        node = self.node
        depth = node.latest_depth
        if depth is None or node.latest_depth_info is None or node.latest_mask is None:
            raise ValueError("missing RGB-D snapshot")
        if any(c.pose.header.stamp != depth.header.stamp for c in node.grasp_candidates):
            raise ValueError("candidate and snapshot stamps differ")
        scene = background(depth, node.latest_depth_info, node.latest_mask, self.limits)
        frames = (depth.header.frame_id, "base_link")
        stamp = Time.from_msg(depth.header.stamp)
        if node.replay and not self.buffer.can_transform(*frames, stamp):
            node.add_log("静止録画の最新 TF を衝突判定に使用")
            stamp = Time()
        tf = self.buffer.lookup_transform(*frames, stamp).transform
        keep, self.tip = run_filter(self.root, scene, to_camera(poses, tf))
        return keep

    def run(self, stage, canceled, blackboard):
        node = self.node
        if canceled():
            raise InterruptedError
        if stage == "filter":
            if not self.compatible or node.get_parameter("grasp.gripper_name").value not in (
                    "", "robotiq_2f_85"):
                raise MotionError("2F-85 と未補正の把持姿勢が必要です")
            self.candidates, self.keep = filter_candidates(
                map(row, node.grasp_candidates), self._collision_check, node.add_log)
            if canceled():
                raise InterruptedError
            self._show_candidates(self.candidates, self.keep, None)
            if not self.keep.any():
                raise MotionError("衝突フィルタを通過した有効な候補がありません")
            return
        if stage == "select":
            self.chosen = select_best(self.candidates, self.keep)
            blackboard["selected_id"] = self.chosen.index
            self._show_candidates(self.candidates, self.keep, self.chosen)
            node.add_log(f"最高スコア #{self.chosen.index} ({self.chosen.score:.3f}) を選択")
            return
        if self.chosen is None or self.chosen.index != blackboard["selected_id"]:
            raise MotionError("選択した候補が一致しません")
        if stage == "pre":
            if not node._plan_client.wait_for_service(timeout_sec=3.0):
                raise MotionError("MoveIt の plan_kinematic_path が見つかりません")
            start = node.motion.still_positions()
            if limit_violations(UR_JOINTS, start):
                raise MotionError("計画開始姿勢が関節制限外です")
            self.path = PickPath(self.chosen, start, self.offset)
        self.path.append(stage, lambda *args: self._plan(*args, canceled=canceled))
        if canceled():
            raise InterruptedError
        if stage == "lift" or node.step_mode:
            msg = DisplayTrajectory(trajectory=list(self.path.paths))
            msg.trajectory_start.joint_state.name = UR_JOINTS
            msg.trajectory_start.joint_state.position = self.path.start
            self.last_display = msg
            self.display.publish(msg)
        if stage == "lift":
            self._draw_path(self.chosen)
            node.add_log(f"{self.path.label} pre/grasp/lift 計画OK（実行なし）")
        else:
            node.add_log(f"#{self.chosen.index} {stage} 計画OK（実行なし）")

    def _marker(self, ns, index, matrix, color, width):
        m = Marker(ns=ns, id=index, type=Marker.LINE_LIST)
        m.header.frame_id = "base_link"
        m.pose = pose(matrix)
        m.scale.x = width
        m.color.r, m.color.g, m.color.b = color
        m.color.a = 1.0
        m.points = [Point(x=x, y=y, z=z) for pair in gripper_lines(self.tip) for x, y, z in pair]
        return m

    def _show_candidates(self, candidates, keep, selected):
        self.filtered = [Marker(action=Marker.DELETEALL)]
        for c, ok in zip(candidates, keep):
            if c is selected:
                ns, color, width = "selected", (1., .86, 0.), .008
            elif ok:
                ns, color, width = "keep", (.1, .9, .3), .004
            else:
                ns, color, width = "drop", (1., .1, .1), .004
            self.filtered.append(self._marker(ns, c.index, c.grasp, color, width))
        # Publish before IK so failed candidates can be inspected as well.
        self.markers.publish(MarkerArray(markers=self.filtered))

    def _draw_path(self, chosen):
        markers = list(self.filtered)
        for i, (stage, _, target) in enumerate(chosen.stages(self.offset)):
            if stage != "grasp":  # already yellow
                color = (0., 1., 1.) if stage == "pre" else (1., .4, 1.)
                markers.append(self._marker(stage, i, target @ self.offset, color, .005))
        self.markers.publish(MarkerArray(markers=markers))
