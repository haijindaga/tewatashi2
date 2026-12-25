"""YASMIN states of the task.

Each state gets a shared TaskContext (see task_node.py) that gives access to
the arm (Motion), the operator approval gate and the status log.
"""

import threading

from sensor_msgs.msg import CameraInfo, Image
from yasmin import State

from isaac_ros_graspgenx_interfaces.action import GenerateGrasps

from tewatashi_task.motion import MotionError

SUCCEEDED = "succeeded"
ABORTED = "aborted"
CANCELED = "canceled"
NO_CAMERA = "no_camera"
NOT_FOUND = "not_found"


class MoveToPose(State):
    """Plan a PTP motion to a named joint pose, wait for approval, execute."""

    def __init__(self, ctx, pose_name):
        super().__init__([SUCCEEDED, ABORTED, CANCELED])
        self._ctx = ctx
        self._pose_name = pose_name
        self.set_description(f"PTP motion to '{pose_name}'")

    def execute(self, blackboard):
        ctx = self._ctx
        try:
            joints = ctx.pose(self._pose_name)
            ctx.log(f"{self._pose_name} への軌道を計画中")
            trajectory = ctx.motion.plan_to_joints(
                joints, skip_if_reached=self._pose_name == "home"
            )
            if trajectory is None:
                if self.is_canceled():
                    return CANCELED
                ctx.log("初期位置（観察姿勢）にいるため移動を省略します")
                return SUCCEEDED
            t = trajectory.points[-1].time_from_start
            seconds = t.sec + t.nanosec * 1e-9
            if self.is_canceled():
                return CANCELED
            if not ctx.wait_for_approval(
                self, f"{self._pose_name} へ移動（約 {seconds:.1f} 秒）。RViz の軌道を確認してください"
            ):
                return CANCELED
            ctx.log(f"{self._pose_name} へ移動中")
            if not ctx.motion.execute(trajectory, self.is_canceled):
                return CANCELED
            ctx.log(f"{self._pose_name} に到着")
            return SUCCEEDED
        except MotionError as exc:
            ctx.log(f"失敗: {exc}", error=True)
            return ABORTED

    def cancel_state(self):
        self._ctx.wake_approval()
        super().cancel_state()


class CaptureImage(State):
    """Wait for one colour image, plus the registered depth image and its
    camera info (for the object point cloud) when they are published.

    Kept in memory only (no files). Without a camera (mock runs) the state
    reports no_camera after a timeout and the task goes on.
    """

    def __init__(self, ctx, topic, depth_topic, depth_info_topic, timeout_sec=3.0):
        super().__init__([SUCCEEDED, NO_CAMERA, CANCELED])
        self._ctx = ctx
        self._topics = (topic, depth_topic, depth_info_topic)
        self._timeout = timeout_sec
        self.set_description(f"wait for one image on {topic} (+ depth)")

    def execute(self, blackboard):
        ctx = self._ctx
        if (ctx.node.replay and ctx.latest_image() is not None
                and ctx.node.latest_depth is not None and ctx.node.latest_depth_info is not None):
            ctx.log("静止録画の取得済み画像を再利用")
            return SUCCEEDED
        topic, depth_topic, info_topic = self._topics
        got = {}
        events = {k: threading.Event() for k in ("color", "depth", "info")}

        def keep(key):
            def callback(msg):
                if key not in got:
                    got[key] = msg
                    events[key].set()
            return callback

        subs = [
            ctx.node.create_subscription(Image, topic, keep("color"), 1,
                                         callback_group=ctx.callback_group),
            ctx.node.create_subscription(Image, depth_topic, keep("depth"), 1,
                                         callback_group=ctx.callback_group),
            ctx.node.create_subscription(CameraInfo, info_topic, keep("info"), 1,
                                         callback_group=ctx.callback_group),
        ]
        try:
            ctx.log("画像を取得中")
            waited = 0.0
            while not events["color"].wait(0.1):
                if self.is_canceled():
                    return CANCELED
                waited += 0.1
                if waited >= self._timeout:
                    ctx.log(f"カメラ画像なし（{topic}）")
                    return NO_CAMERA
            # Depth arrives at the same rate; give it up to one second more.
            for _ in range(10):
                if events["depth"].is_set() and events["info"].is_set():
                    break
                threading.Event().wait(0.1)
            color = got["color"]
            ctx.set_latest_image(color)
            depth, info = got.get("depth"), got.get("info")
            if depth is not None and info is not None:
                ctx.set_latest_depth(depth, info)
                ctx.log(f"画像を取得 ({color.width}x{color.height}、深度あり)")
            else:
                ctx.set_latest_depth(None, None)
                ctx.log(f"画像を取得 ({color.width}x{color.height})。深度なし（把持候補は作れません）")
            return SUCCEEDED
        finally:
            for sub in subs:
                ctx.node.destroy_subscription(sub)


class SegmentObject(State):
    """Ask the SAM3 service for a mask of the target object in the last image."""

    def __init__(self, ctx, timeout_sec=180.0):
        # The first call also loads the model, hence the long timeout.
        super().__init__([SUCCEEDED, NOT_FOUND, ABORTED, CANCELED])
        self._ctx = ctx
        self._timeout = timeout_sec
        self.set_description("SAM3: mask of the target object")

    def execute(self, blackboard):
        ctx = self._ctx
        image = ctx.latest_image()
        if image is None:
            ctx.log("切り出し: 画像がありません", error=True)
            return ABORTED
        target = ctx.target_object()
        client = ctx.segment_client()
        if not client.wait_for_service(timeout_sec=2.0):
            ctx.log("切り出し: sam3_server が起動していません", error=True)
            return ABORTED
        ctx.log(f"「{target}」を切り出し中（初回はモデル読み込みで時間がかかります）")
        request = ctx.segment_request(image, target)
        future = client.call_async(request)
        waited = 0.0
        while not future.done():
            if self.is_canceled():
                future.cancel()
                return CANCELED
            if waited > self._timeout:
                ctx.log("切り出し: 時間切れ", error=True)
                return ABORTED
            threading.Event().wait(0.1)
            waited += 0.1
        res = future.result()
        if res is None:
            ctx.log("切り出し: 応答なし", error=True)
            return ABORTED
        if not res.success:
            ctx.log(f"切り出し: {res.message}", error=("error" in res.message))
            return NOT_FOUND if "not found" in res.message else ABORTED
        ctx.set_latest_mask(res.mask, res.score)
        ctx.log(f"切り出し成功: {res.message}（パネルの「切り出し結果」に表示）")
        return SUCCEEDED


class BuildCloud(State):
    """Require a new cloud from the current depth/mask before requesting grasps."""

    def __init__(self, ctx):
        super().__init__([SUCCEEDED, ABORTED, CANCELED])
        self.ctx = ctx
        self.set_description("Wait for the segmented object cloud")

    def execute(self, blackboard):
        ctx = self.ctx
        depth = ctx.node.latest_depth
        if depth is None or ctx.node.latest_mask is None:
            ctx.log("点群生成には深度とマスクが必要です", error=True)
            return ABORTED
        ctx.node.cloud_ready.clear()
        if not ctx.publish_snapshot(ctx.node.latest_mask):
            ctx.log("点群の入力を送信できません", error=True)
            return ABORTED
        for _ in range(100):
            if self.is_canceled():
                return CANCELED
            if ctx.node.cloud_ready.wait(0.1):
                ctx.log(f"物体点群を確認（{ctx.node.cloud_count} 点）")
                return SUCCEEDED
        ctx.log("撮影時刻に一致する物体点群を受信できません", error=True)
        return ABORTED


class WaitNext(State):
    def __init__(self, node, label):
        super().__init__([SUCCEEDED, CANCELED])
        self.node = node
        self.label = label
        self.set_description("Wait for Next (no motion)")

    def execute(self, blackboard):
        if not self.node.step_mode:
            return SUCCEEDED
        ok = self.node.steps.wait(self.label, self.node.publish_status, self.is_canceled)
        return SUCCEEDED if ok else CANCELED


class GenerateGraspCandidates(State):
    """Ask the GraspGenX action for grasp candidates of the segmented object.

    Interface: /graspgenx/generate_grasps (isaac_ros_graspgenx_interfaces/
    GenerateGrasps, as in Isaac ROS). The goal names the snapshot's header, so
    the grasps belong to this capture's object cloud. Candidates are only
    generated and shown (RViz); choosing one is not done here.
    """

    def __init__(self, ctx, timeout_sec=180.0):
        # The first call also loads the GraspGenX model, hence the long timeout.
        super().__init__([SUCCEEDED, NOT_FOUND, ABORTED, CANCELED])
        self._ctx = ctx
        self._timeout = timeout_sec
        self.set_description("GraspGenX: grasp candidates (no selection)")

    def execute(self, blackboard):
        ctx = self._ctx
        header = ctx.snapshot_header()
        if header is None:
            ctx.log("把持候補: 深度またはマスクがありません。この段階は飛ばします")
            return NOT_FOUND
        client = ctx.grasp_client()
        if not client.wait_for_server(timeout_sec=2.0):
            ctx.log("把持候補: graspgenx ノードが起動していません", error=True)
            return ABORTED
        goal = GenerateGrasps.Goal()
        goal.object.object_id = 1
        goal.object.header = header
        settings = ctx.grasp_settings()
        goal.gripper_name = settings["gripper_name"]
        goal.num_grasps = settings["num_grasps"]
        goal.grasp_confidence_threshold = settings["threshold"]
        goal.top_k_grasps = settings["top_k"]
        goal.random_seed = 0
        ctx.log("把持候補を生成中（初回はモデル読み込みで時間がかかります）")
        send = client.send_goal_async(goal)
        handle = self._wait(send)
        if handle is None:
            return CANCELED if self.is_canceled() else ABORTED
        if not handle.accepted:
            ctx.log("把持候補: 依頼が拒否されました", error=True)
            return ABORTED
        result = self._wait(handle.get_result_async(), cancel=handle)
        if result is None:
            return CANCELED if self.is_canceled() else ABORTED
        res = result.result
        candidates = res.object_result.candidates
        ctx.set_grasp_candidates(candidates)
        if not res.object_result.success or not candidates:
            ctx.log(f"把持候補なし: {res.message}")
            return NOT_FOUND
        ctx.log(f"把持候補 {len(candidates)} 個（最高スコア {candidates[0].confidence:.2f}）。"
                "RViz の GraspCandidates に表示")
        return SUCCEEDED

    def _wait(self, future, cancel=None):
        waited = 0.0
        while not future.done():
            if self.is_canceled():
                if cancel is not None:
                    cancel.cancel_goal_async()
                return None
            if waited > self._timeout:
                self._ctx.log("把持候補: 時間切れ", error=True)
                if cancel is not None:
                    cancel.cancel_goal_async()
                return None
            threading.Event().wait(0.1)
            waited += 0.1
        return future.result()
