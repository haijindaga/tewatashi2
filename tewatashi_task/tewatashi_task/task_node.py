"""Resident task node.

Started once (from tewatashi_bringup) and then driven by the operator:

  ~/start   std_srvs/Trigger  run the task state machine from the beginning
  ~/stop    std_srvs/Trigger  cancel the running state machine and stop the arm
  ~/home    std_srvs/Trigger  return to the observation pose (only when idle)
  ~/perceive std_srvs/Trigger capture -> SAM3 -> grasp candidates, no motion
                              (also usable with rosbag replay)
  ~/preview std_srvs/Trigger recognition + collision filter + planning only
  ~/next    tewatashi_interfaces/NextStep  advance one observation/planning step
  ~/redisplay std_srvs/Trigger repeat the saved preview without planning
  ~/approve std_srvs/Trigger  approve the motion that is waiting
  ~/set_require_approval std_srvs/SetBool
                              ask before every motion (cannot be turned off on
                              real hardware)
  ~/status  std_msgs/String   JSON status for the operator panel (latched)

The Trigger-service style follows the UR driver's dashboard client
(/dashboard_client/play, /stop, ...). State machines are YASMIN and are shown
in yasmin_viewer.
"""

import collections
import json
import threading
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from moveit_msgs.srv import GetMotionPlan
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from yasmin import Blackboard, StateMachine
from yasmin_ros import set_ros_loggers
from yasmin_viewer import YasminViewerPub

from tewatashi_task.motion import Motion, MotionError

# Same values as config/task.yaml (used only if the yaml is not loaded).
DEFAULT_POSES = {
    "home": [-0.0097, -1.5744, -1.5786, -1.5841, 1.5723, -3.1542],
}
from isaac_ros_graspgenx_interfaces.action import GenerateGrasps
from tewatashi_interfaces.srv import NextStep, Segment
from tewatashi_task.steps import StepGate
from tewatashi_task.states import (
    ABORTED, CANCELED, NO_CAMERA, NOT_FOUND, SUCCEEDED, CaptureImage, GenerateGraspCandidates,
    BuildCloud, MoveToPose, SegmentObject, WaitNext,
)

DONE = "done"
FAILED = "failed"


class TaskContext:
    """What the states may use. Keeps the states free of node plumbing."""

    def __init__(self, owner):
        self._owner = owner
        self.node = owner
        self.callback_group = owner.motion_group
        self.motion = owner.motion
        self._approve = threading.Event()

    def pose(self, name):
        if name not in self._owner.poses:
            raise MotionError(f"pose.{name} が正しく設定されていません（task.yaml を確認）")
        return self._owner.poses[name]

    def log(self, text, error=False):
        self._owner.add_log(text, error)

    def set_latest_image(self, msg):
        self._owner.latest_image = msg

    def latest_image(self):
        return self._owner.latest_image

    def set_latest_mask(self, mask, score):
        self._owner.latest_mask = mask
        self._owner.latest_mask_score = score

    def set_latest_depth(self, depth, info):
        self._owner.latest_depth = depth
        self._owner.latest_depth_info = info
        self._owner.snapshot = None

    def publish_snapshot(self, mask):
        """Publish depth, camera info and mask with one header (the depth's),
        for the masked point cloud node. False if there is no depth."""
        return self._owner.publish_snapshot(mask)

    def snapshot_header(self):
        return self._owner.snapshot

    def grasp_client(self):
        return self._owner.grasp_client

    def grasp_settings(self):
        g = self._owner.get_parameter
        return {
            "gripper_name": g("grasp.gripper_name").value,
            "num_grasps": int(g("grasp.num_grasps").value),
            "threshold": float(g("grasp.confidence_threshold").value),
            "top_k": int(g("grasp.top_k").value),
        }

    def set_grasp_candidates(self, candidates):
        self._owner.grasp_candidates = list(candidates)

    def target_object(self):
        # Read at every run, so `ros2 param set /tewatashi_task target_object ...`
        # takes effect without a restart.
        return self._owner.get_parameter("target_object").value

    def segment_client(self):
        return self._owner.segment_client

    @staticmethod
    def segment_request(image, prompt):
        return Segment.Request(image=image, prompt=prompt)

    def wait_for_approval(self, state, text):
        """Block until the operator approves. False if the state was canceled."""
        if not self._owner.require_approval:
            return True
        self._approve.clear()
        self._owner.set_waiting(text)
        try:
            while not self._approve.wait(0.1):
                if state.is_canceled():
                    return False
            return not state.is_canceled()
        finally:
            self._owner.set_waiting(None)

    def approve(self):
        self._approve.set()

    def wake_approval(self):
        self._approve.set()


class TaskNode(Node):
    def __init__(self):
        super().__init__("tewatashi_task")
        set_ros_loggers(self)
        self.declare_parameter("use_fake_hardware", True)
        self.declare_parameter("velocity_scaling", 0.1)
        self.declare_parameter("acceleration_scaling", 0.1)
        self.declare_parameter("require_approval", True)
        self.declare_parameter("home_on_startup", False)
        self.declare_parameter("image_topic", "/camera/camera/color/image_raw")
        # How long CAPTURE waits for an image (long in rosbag replay, where the
        # bag starts after the request).
        self.declare_parameter("capture_timeout_sec", 3.0)
        self.declare_parameter("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter(
            "depth_info_topic", "/camera/camera/aligned_depth_to_color/camera_info")
        # GraspGenX goal (same meaning as Isaac ROS GenerateGrasps):
        # empty gripper_name = the grasp node's default_gripper_name.
        self.declare_parameter("grasp.gripper_name", "")
        self.declare_parameter("grasp.num_grasps", 200)
        self.declare_parameter("grasp.confidence_threshold", -1.0)
        self.declare_parameter("grasp.top_k", 100)
        self.replay = self.declare_parameter("replay_mode", False).value
        self.step_mode = self.declare_parameter("step_mode", False).value
        self.steps = StepGate()
        replay_preview = self.declare_parameter("grasp_preview", False).value
        if replay_preview and not self.replay:
            raise ValueError("grasp_preview requires replay_mode")
        self.preview = self.declare_parameter("enable_pick_preview", False).value or replay_preview
        self.declare_parameter("target_object", "hammer")
        self.declare_parameter("pose_names", ["home"])
        # Poses are joint angles in RADIANS (task.yaml). Declared with dynamic
        # typing so that an integer list does not kill the node; the values are
        # checked in _read_poses() and again before every plan.
        any_type = ParameterDescriptor(dynamic_typing=True)
        for name in self.get_parameter("pose_names").value:
            self.declare_parameter(f"pose.{name}", DEFAULT_POSES.get(name), any_type)

        p = self.get_parameter
        self.fake = p("use_fake_hardware").value
        if self.replay and (not self.fake or p("home_on_startup").value
                            or not p("use_sim_time").value):
            raise ValueError("replay requires simulated time, fake hardware and no startup motion")
        self.require_approval = bool(p("require_approval").value)
        if not self.fake and not self.require_approval:
            self.get_logger().warn("require_approval is forced to true on real hardware")
            self.require_approval = True
        self.poses, pose_errors = self._read_poses(p("pose_names").value)

        self.motion_group = ReentrantCallbackGroup()
        self.motion = Motion(
            self, self.motion_group, p("velocity_scaling").value, p("acceleration_scaling").value
        )
        self.latest_image = None
        self.latest_mask = None
        self.latest_mask_score = 0.0
        self.segment_client = self.create_client(
            Segment, "/sam3_server/segment", callback_group=self.motion_group
        )

        self._lock = threading.Lock()
        self._log = collections.deque(maxlen=30)
        self._waiting_text = None
        self._running_sm = None
        self._running_name = None
        self._last_result = "-"
        self._worker = None

        self.ctx = TaskContext(self)
        self.latest_depth = None
        self.latest_depth_info = None
        self.snapshot = None
        self.grasp_candidates = []
        # Keep the volatile subscription alive across steps. A new subscription
        # at the moment of publication could miss a one-shot cloud in Humble.
        self.cloud_ready = threading.Event()
        self.cloud_count = 0
        self.create_subscription(PointCloud2, "/graspgenx/segmented_object_cloud",
                                 self._on_cloud, 1, callback_group=self.motion_group)
        self._snap_pubs = (
            self.create_publisher(Image, "/tewatashi/snapshot/depth", 1),
            self.create_publisher(CameraInfo, "/tewatashi/snapshot/camera_info", 1),
            self.create_publisher(Image, "/tewatashi/snapshot/mask", 1),
        )
        self.grasp_client = ActionClient(
            self, GenerateGrasps, "/graspgenx/generate_grasps", callback_group=self.motion_group)
        topics = (p("image_topic").value, p("depth_topic").value, p("depth_info_topic").value,
                  float(p("capture_timeout_sec").value))
        self.task_sm = self._build_task_sm(topics)
        self.home_sm = self._build_home_sm()
        self.perceive_sm = self._build_perceive_sm(topics)
        self.preview_sm = self._build_perceive_sm(topics, plan=True) if self.preview else None
        # YasminViewerPub uses the supplied node's clock. Keep the bag clock
        # for TF, but continue publishing the FSM even after the final frame.
        self.viewer_node = (Node("tewatashi_fsm_monitor", use_global_arguments=False)
                            if self.replay else self)
        machines = [(self.perceive_sm, "PERCEIVE")]
        if not self.replay:
            machines.extend([(self.task_sm, "TASK"), (self.home_sm, "HOME")])
        if self.preview:
            machines.append((self.preview_sm, "PREVIEW"))
        self._viewers = [YasminViewerPub(sm, name, node=self.viewer_node)
                         for sm, name in machines]
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._status_pub = self.create_publisher(String, "~/status", status_qos)
        srv_group = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, "~/start", self._on_start, callback_group=srv_group)
        self.create_service(Trigger, "~/stop", self._on_stop, callback_group=srv_group)
        self.create_service(Trigger, "~/home", self._on_home, callback_group=srv_group)
        self.create_service(Trigger, "~/perceive", self._on_perceive, callback_group=srv_group)
        self.create_service(Trigger, "~/preview", self._on_preview, callback_group=srv_group)
        self.create_service(NextStep, "~/next", self._on_next, callback_group=srv_group)
        self.create_service(SetBool, "~/set_step_mode", self._on_step_mode, callback_group=srv_group)
        self.create_service(Trigger, "~/redisplay", self._on_redisplay, callback_group=srv_group)
        self.create_service(Trigger, "~/approve", self._on_approve, callback_group=srv_group)
        self.create_service(
            SetBool, "~/set_require_approval", self._on_set_approval, callback_group=srv_group
        )
        # Republish for a browser connecting after /clock stops at the end of a bag.
        self._status_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.5, self.publish_status, callback_group=srv_group, clock=self._status_clock)
        # Startup readiness and plan-only requests during replay.
        self._plan_client = self.create_client(GetMotionPlan, "plan_kinematic_path")

        mode = "録画" if self.replay else ("模擬ハードウェア" if self.fake else "実機")
        self.add_log(f"起動しました（{mode}、速度 {p('velocity_scaling').value:.0%}）")
        for text in pose_errors:
            self.add_log(text, error=True)
        if p("home_on_startup").value:
            self._startup_timer = self.create_timer(
                2.0, self._startup_home, callback_group=srv_group
            )

    def _read_poses(self, names):
        """Read pose.<name> parameters. Returns (poses, error texts)."""
        poses, errors = {}, []
        for name in names:
            value = self.get_parameter(f"pose.{name}").value
            try:
                joints = [float(v) for v in value]
            except (TypeError, ValueError):
                errors.append(f"pose.{name} が数値のリストではありません: {value}")
                continue
            if len(joints) != 6:
                errors.append(f"pose.{name} は 6 個の値が必要です（{len(joints)} 個）")
                continue
            if any(abs(v) > 6.2832 for v in joints):
                errors.append(
                    f"pose.{name} = {value} は度で書かれているようです。"
                    "task.yaml にはラジアンで書いてください（例: -90 度 → -1.5708）"
                )
                continue
            poses[name] = joints
        return poses, errors

    # ---------------------------------------------------------------- machines
    def _build_task_sm(self, topics):
        sm = StateMachine(outcomes=[DONE, FAILED, CANCELED])
        sm.add_state(
            "GO_HOME", MoveToPose(self.ctx, "home"),
            transitions={SUCCEEDED: "CAPTURE", ABORTED: FAILED, CANCELED: CANCELED},
        )
        self._add_perception(sm, topics)
        sm.set_sigint_handler(False)
        return sm

    def _add_perception(self, sm, topics, *, plan=False):
        # A checkpoint can lead only to a non-motion state in this list.
        stages = [
            ("CAPTURE", "画像取得", CaptureImage(self.ctx, *topics), {NO_CAMERA: FAILED}),
            ("SEGMENT", "SAM3 で切り出し", SegmentObject(self.ctx), {NOT_FOUND: FAILED}),
            ("CLOUD", "物体点群を生成", BuildCloud(self.ctx), {}),
            ("GRASPS", "把持候補を生成", GenerateGraspCandidates(self.ctx), {NOT_FOUND: FAILED}),
        ]
        if plan:
            from tewatashi_task.pick_preview import PickPreview, PreviewStage
            self.pick_preview = PickPreview(self)
            for name, label, key in (
                ("FILTER", "衝突判定", "filter"),
                ("SELECT", "最高スコアの候補を選択", "select"),
                ("PLAN_PRE", "接近経路を計画", "pre"),
                ("PLAN_GRASP", "把持位置まで計画", "grasp"),
                ("PLAN_LIFT", "持ち上げ経路を計画", "lift"),
            ):
                stages.append((name, label, PreviewStage(self.pick_preview, key), {}))

        for i, (name, label, state, extra) in enumerate(stages):
            if i:
                sm.add_state("WAIT_" + name, WaitNext(self, label),
                             transitions={SUCCEEDED: name, CANCELED: CANCELED})
            target = "WAIT_" + stages[i + 1][0] if i + 1 < len(stages) else DONE
            transitions = {SUCCEEDED: target, CANCELED: CANCELED, **extra}
            if name != "CAPTURE":
                transitions[ABORTED] = FAILED
            sm.add_state(name, state, transitions=transitions)

    def _build_perceive_sm(self, topics, *, plan=False):
        sm = StateMachine(outcomes=[DONE, FAILED, CANCELED])
        self._add_perception(sm, topics, plan=plan)
        sm.set_sigint_handler(False)
        return sm

    def _build_home_sm(self):
        sm = StateMachine(outcomes=[DONE, FAILED, CANCELED])
        sm.add_state(
            "GO_HOME", MoveToPose(self.ctx, "home"),
            transitions={SUCCEEDED: DONE, ABORTED: FAILED, CANCELED: CANCELED},
        )
        sm.set_sigint_handler(False)
        return sm

    # ---------------------------------------------------------------- running
    def _run(self, name, sm):
        if sm is None:
            return False, "把持計画が無効です"
        if self.replay and sm is not self.perceive_sm and sm is not self.preview_sm:
            return False, "録画中は認識・計画のみ利用できます"
        with self._lock:
            if self._worker is not None and self._worker.is_alive():
                return False, f"実行中です（{self._running_name}）。先に停止してください"
            self._running_sm = sm
            if self.preview:
                self.pick_preview.clear()
            self.snapshot = self.latest_mask = None
            self.grasp_candidates = []
            self._running_name = name
            self._worker = threading.Thread(target=self._worker_main, args=(name, sm), daemon=True)
            self._worker.start()
        return True, f"{name} を開始しました"

    def _worker_main(self, name, sm):
        self.add_log(f"[{name}] 開始")
        try:
            outcome = sm(Blackboard())
        except Exception as exc:  # YASMIN raises when canceled as a whole
            outcome = CANCELED if sm.is_canceled() else FAILED
            if outcome == FAILED:
                self.add_log(f"[{name}] 例外: {exc}", error=True)
        result = {DONE: "完了", FAILED: "失敗", CANCELED: "停止"}.get(outcome, outcome)
        with self._lock:
            self._running_sm = None
            self._running_name = None
            if self.preview and outcome != DONE:
                self.pick_preview.last_display = None
            self._last_result = f"{name}: {result}"
        self.add_log(f"[{name}] {result}", error=(outcome == FAILED))

    def _startup_home(self):
        self.destroy_timer(self._startup_timer)
        waiting_for = []
        if self.motion.current_joint_state() is None:
            waiting_for.append("joint_states")
        if not self._plan_client.service_is_ready():
            waiting_for.append("move_group")
        if waiting_for:
            self.add_log(f"{' と '.join(waiting_for)} の起動待ち（初期位置への移動は後で）")
            self._startup_timer = self.create_timer(3.0, self._startup_home)
            return
        self._run("HOME", self.home_sm)

    # ---------------------------------------------------------------- services
    def _on_start(self, _req, res):
        res.success, res.message = self._run("TASK", self.task_sm)
        return res

    def _on_home(self, _req, res):
        res.success, res.message = self._run("HOME", self.home_sm)
        return res

    def _on_preview(self, _req, res):
        res.success, res.message = self._run("PREVIEW", self.preview_sm)
        return res

    def _on_perceive(self, _req, res):
        res.success, res.message = self._run("PERCEIVE", self.perceive_sm)
        return res

    def _on_cloud(self, msg):
        if (self.snapshot is not None and msg.header == self.snapshot
                and msg.width * msg.height and len(msg.data)):
            self.cloud_count = msg.width * msg.height
            self.cloud_ready.set()

    def publish_snapshot(self, mask):
        depth, info = self.latest_depth, self.latest_depth_info
        if depth is None or info is None:
            return False
        if (mask.width, mask.height) != (depth.width, depth.height):
            self.add_log(
                f"マスク {mask.width}x{mask.height} と深度 {depth.width}x{depth.height} の大きさが"
                "違うため、物体の点群は作れません", error=True)
            return False
        mask.header = depth.header
        info.header = depth.header
        depth_pub, info_pub, mask_pub = self._snap_pubs
        self.snapshot = depth.header
        depth_pub.publish(depth)
        info_pub.publish(info)
        mask_pub.publish(mask)
        return True

    def _on_stop(self, _req, res):
        with self._lock:
            sm = self._running_sm
        if not self.replay:
            self.motion.stop()
        if sm is not None:
            sm.cancel_state_machine()
            self.add_log("録画プレビューを中止しました" if self.replay else
                         "停止しました。やり直すときは、周囲と現在の姿勢を確認して「スタート」")
            res.message = "停止しました"
        else:
            res.message = ("実行中のものはありません" if self.replay else
                           "実行中のものはありません（念のため停止指令は送りました）")
        res.success = True
        return res

    def _on_next(self, req, res):
        res.success = self.steps.advance(req.step_id)
        res.message = "進めます" if res.success else "現在の確認待ちと一致しません"
        self.publish_status()
        return res

    def _on_step_mode(self, req, res):
        with self._lock:
            res.success = self._running_sm is None
            if res.success:
                self.step_mode = bool(req.data)
        res.message = "変更しました" if res.success else "処理中は変更できません"
        self.publish_status()
        return res

    def _on_redisplay(self, _req, res):
        with self._lock:
            msg = self.pick_preview.last_display if self.preview else None
            if msg is not None:
                self.pick_preview.display.publish(msg)
        res.success = msg is not None
        res.message = "軌道を再配信しました" if res.success else "表示できる軌道がありません"
        return res

    def _on_approve(self, _req, res):
        if self._waiting_text is None:
            res.success, res.message = False, "承認待ちではありません"
        else:
            self.ctx.approve()
            res.success, res.message = True, "承認しました"
        return res

    def _on_set_approval(self, req, res):
        if self.replay:
            res.success, res.message = False, "録画中は承認設定を変更できません"
            return res
        if not req.data and not self.fake:
            res.success, res.message = False, "実機では確認を外せません"
            return res
        self.require_approval = bool(req.data)
        self.add_log("動作前の確認: " + ("あり" if req.data else "なし（模擬のみ）"))
        res.success, res.message = True, "変更しました"
        return res

    # ---------------------------------------------------------------- status
    def add_log(self, text, error=False):
        stamp = time.strftime("%H:%M:%S")
        with self._lock:
            self._log.append({"t": stamp, "text": text, "error": error})
        # One call site per severity: rclpy raises "Logger severity cannot be
        # changed between calls" if the same line logs at two levels.
        if error:
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)
        self.publish_status()

    def set_waiting(self, text):
        with self._lock:
            self._waiting_text = text
        self.publish_status()

    def publish_status(self):
        with self._lock:
            sm = self._running_sm
            status = {
                "mode": "replay" if self.replay else ("mock" if self.fake else "real"),
                "can_preview": self.preview,
                "step_mode": self.step_mode,
                "step": self.steps.status(),
                "has_path": self.preview and self.pick_preview.last_display is not None,
                "snapshot_ready": self.latest_image is not None and self.latest_depth is not None,
                "busy": sm is not None,
                "task": self._running_name,
                "state": sm.get_current_state() if sm is not None else "",
                "waiting_approval": self._waiting_text is not None,
                "approval_text": self._waiting_text or "",
                "require_approval": self.require_approval,
                "last_result": self._last_result,
                "log": list(self._log),
            }
        self._status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))


def main():
    rclpy.init()
    node = TaskNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    if node.replay:
        executor.add_node(node.viewer_node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if not node.replay:
            node.motion.stop()
        with node._lock:
            sm = node._running_sm
        if sm is not None:
            sm.cancel_state_machine()
        if node.replay:
            node.viewer_node.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
