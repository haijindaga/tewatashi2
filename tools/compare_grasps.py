#!/usr/bin/env python3
"""One stationary replay snapshot. Start before replay.launch.py perception:=true.

No robot or action calls. GraspGenX's own environment runs its official filter.
Reference: NVlabs/GraspGenX 16349a5, scripts/demo_scene_pc.py:384-402.
"""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np


def official_filter(source, output):
    """Run inside ~/GraspGenX/.venv, separately from ROS and SAM3."""
    import trimesh
    from graspgenx.serving.types import SweepVolumeParams
    from graspgenx.utils.collision_filter import filter_colliding_grasps
    from graspgenx.x_grippers import resolve_gripper_info

    name = "robotiq_2f_85"
    mesh = resolve_gripper_info(name).collision_mesh
    if mesh is None or not len(mesh.faces):
        raise RuntimeError("2F-85 collision mesh unavailable")
    with np.load(source, allow_pickle=False) as data:
        scene, poses = data["scene"], data["poses"]
    # Same sample counts and clearance as demo_scene_pc. Fix the sample seed
    # for comparisons; smaller batches limit extra VRAM alongside the servers.
    import inspect
    sample = trimesh.sample.sample_surface
    if "seed" in inspect.signature(sample).parameters:
        samples, _ = sample(mesh, 2000, seed=0)
    else:
        np.random.seed(0)
        samples, _ = sample(mesh, 2000)
    if len(scene) > 8192:
        scene = scene[np.random.default_rng(0).choice(len(scene), 8192, replace=False)]
    keep = filter_colliding_grasps(
        scene_pc=scene, grasp_poses=poses, gripper_surface_points=samples,
        collision_threshold=0.02, batch_size=2)
    params = SweepVolumeParams.from_gripper_config(name).to_dict()
    np.savez(output, keep=keep, tip=float(params.get("fingertip_depth") or 0.14))


def background(depth, info, mask, limits=(0.05, 2.0)):
    from tewatashi_perception.grasp_utils import depth_to_meters, masked_points

    if not depth.header.frame_id or any(
            msg.header != depth.header or (msg.height, msg.width) != (depth.height, depth.width)
            for msg in (mask, info)):
        raise ValueError("snapshot frames, stamps or dimensions differ")
    if mask.encoding != "mono8" or depth.is_bigendian or min(info.k[0], info.k[4]) <= 0:
        raise ValueError("unsupported mask, depth byte order or intrinsics")
    meters = depth_to_meters(depth.data, depth.encoding, depth.height, depth.width, depth.step)
    target = np.frombuffer(mask.data, np.uint8).reshape(mask.height, mask.step)[:, :mask.width]
    if not target.any():
        raise ValueError("empty target mask")
    scene = masked_points(meters, target == 0, info.k, *limits)
    if not len(scene) or not np.isfinite(scene).all():
        raise ValueError("empty or invalid background; cannot judge clearance")
    return scene


def matrix(v, q):
    from tewatashi_perception.grasp_utils import pose7_to_matrix

    return pose7_to_matrix([v.x, v.y, v.z, q.x, q.y, q.z, q.w])


def replay_settings(node, root):
    """Read the configuration used by this replay, not a second YAML copy."""
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python

    def read(name, *keys):
        client = node.create_client(GetParameters, f"/{name}/get_parameters")
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(f"{name} is unavailable; keep replay running")
        future = client.call_async(GetParameters.Request(names=list(keys)))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        if not future.done():
            raise TimeoutError(f"no parameter response from {name}")
        return [parameter_value_to_python(v) for v in future.result().values]

    sim, requested = read("tewatashi_task", "use_sim_time", "grasp.gripper_name")
    default, tool, checkout = read("graspgenx_generate_grasp_node",
                                   "default_gripper_name", "grasp_pose_tool", "graspgenx_root")
    if not sim or (requested or default) != "robotiq_2f_85":
        raise ValueError("requires 2F-85 and recorded replay with use_sim_time")
    if list(tool) != [0, 0, 0, 0, 0, 0, 1]:
        raise ValueError("requires unshifted gripper-base poses (identity grasp_pose_tool)")
    if Path(checkout).expanduser().resolve() != root:
        raise ValueError(f"replay uses {checkout}; pass the same checkout with --root")
    return read("masked_point_cloud", "min_depth_m", "max_depth_m")


def to_camera(base, transform):
    camera = matrix(transform.translation, transform.rotation) @ base
    if not np.isfinite(camera).all():
        raise ValueError("non-finite grasp transform")
    return camera


def run_filter(root, scene, camera_poses):
    python = root / ".venv/bin/python"
    if not python.is_file():
        raise FileNotFoundError(python)
    with tempfile.TemporaryDirectory() as temp:
        src, dst = (Path(temp) / name for name in ("scene.npz", "result.npz"))
        np.savez(src, scene=scene, poses=camera_poses.astype(np.float32))
        # -c loads the script from the checkout working directory so the
        # project's own graspgenx package is visible even without pip install.
        subprocess.run([str(python), "-c",
                        "import runpy,sys; runpy.run_path(sys.argv[1])['official_filter'](*sys.argv[2:])",
                        str(Path(__file__).resolve()), str(src), str(dst)],
                       cwd=root, timeout=180, check=True)
        with np.load(dst, allow_pickle=False) as data:
            keep, tip = data["keep"], float(data["tip"])
    if keep.dtype != np.bool_ or keep.shape != (len(camera_poses),):
        raise ValueError("unexpected GraspGenX filter response")
    return keep, tip


def summary(base_poses, keep):
    if not len(keep) or len(base_poses) != len(keep):
        raise ValueError("missing or inconsistent candidate data")
    n = int(keep.sum())
    ranks = np.flatnonzero(keep) + 1
    print(f"top-k {len(keep)} → kept {n}, removed {len(keep)-n}, "
          f"best remaining rank: {ranks[0] if n else 'none'}")
    print("rank    approach from down    closing tilt    filter")
    for i, (pose, ok) in enumerate(zip(base_poses, keep), 1):
        down = np.degrees(np.arccos(np.clip(-pose[2, 2], -1, 1)))
        tilt = np.degrees(np.arcsin(np.clip(abs(pose[2, 0]), 0, 1)))
        print(f"#{i:<4} {down:16.1f}° {tilt:15.1f}°    {'KEEP' if ok else 'DROP'}")


def markers(array, keep, tip):
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker, MarkerArray
    from tewatashi_perception.grasp_utils import gripper_lines

    result = MarkerArray()
    for i, (pose, ok) in enumerate(zip(array.poses, keep)):
        m = Marker(header=array.header, pose=pose, id=i, type=Marker.LINE_LIST)
        m.ns = ("top20" if i < 20 else "rest") + ("_kept" if ok else "_removed")
        m.scale.x = 0.003
        m.color.r, m.color.g, m.color.b = (0.1, 0.9, 0.3) if ok else (1., 0.1, 0.1)
        m.color.a = 1.
        m.points = [Point(x=x, y=y, z=z) for pair in gripper_lines(tip) for x, y, z in pair]
        result.markers.append(m)
    return result


def main():
    import message_filters
    import rclpy
    from geometry_msgs.msg import PoseArray
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import Buffer, TransformListener
    from visualization_msgs.msg import MarkerArray

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path.home() / "GraspGenX")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("compare_grasps")
    try:
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pub = node.create_publisher(MarkerArray, "/graspgenx/collision_comparison", qos)
        inputs = [message_filters.Subscriber(node, kind, name, qos_profile=5)
                  for kind, name in [(Image, "/tewatashi/snapshot/depth"),
                                     (CameraInfo, "/tewatashi/snapshot/camera_info"),
                                     (Image, "/tewatashi/snapshot/mask"),
                                     (PoseArray, "/graspgenx/grasp_candidates")]]
        sync = message_filters.TimeSynchronizer(inputs, 3)
        received = []
        sync.registerCallback(lambda *msgs: received.append(msgs))
        print("Waiting for one replay snapshot + candidate array. Start replay now.", flush=True)
        deadline = time.monotonic() + 360
        while not received and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.5)
            if time.monotonic() > deadline:
                raise TimeoutError("no matched snapshot; start this tool before replay")
        if not received:
            return
        depth, info, mask, array = received[0]
        if array.header.frame_id != "base_link" or not array.poses:
            raise ValueError("need nonempty base_link candidates")
        limits = replay_settings(node, args.root.resolve())
        scene = background(depth, info, mask, limits)
        # Mirror the stationary replay fallback in graspgenx_node.py.
        frames = (depth.header.frame_id, array.header.frame_id)
        stamp = Time.from_msg(depth.header.stamp)
        if not buffer.can_transform(*frames, stamp):
            print("Using latest TF (stationary bag only)", file=sys.stderr)
            stamp = Time()
        tf = buffer.lookup_transform(*frames, stamp).transform
        base = np.stack([matrix(p.position, p.orientation) for p in array.poses])
        camera = to_camera(base, tf)
        print(f"Background: {len(scene)} points, filter: 20 mm, 2F-85", flush=True)
        keep, tip = run_filter(args.root.resolve(), scene, camera)
        summary(base, keep)
        display = markers(array, keep, tip)
        pub.publish(display)
        # RViz displays added after the result may request volatile QoS.
        node.create_timer(2.0, lambda: pub.publish(display))
        print("RViz: /graspgenx/collision_comparison (hide rest_* for top 20). Ctrl+C to exit.",
              flush=True)
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
