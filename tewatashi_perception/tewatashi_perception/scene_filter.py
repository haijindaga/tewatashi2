"""Stationary RGB-D replay filter shared by the comparison tool and pick preview.

Reference: NVlabs/GraspGenX 16349a5, scripts/demo_scene_pc.py:384-402.
The official filter runs in the GraspGenX venv, outside ROS.
"""
from pathlib import Path
import subprocess
import tempfile

import numpy as np


def official_filter(source, output):
    """Run inside ~/GraspGenX/.venv, separately from ROS and SAM3."""
    import trimesh
    from graspgenx.serving.types import SweepVolumeParams
    from graspgenx.utils.collision_filter import filter_colliding_grasps
    from graspgenx.x_grippers import resolve_gripper_info

    name = "robotiq_2f_85"
    mesh = resolve_gripper_info(name).collision_mesh
    if mesh is None or not len(mesh.faces) or type(mesh).__name__ == "Box":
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
    if not np.isfinite(tip) or tip <= 0:
        raise ValueError("invalid fingertip depth")
    return keep, tip
