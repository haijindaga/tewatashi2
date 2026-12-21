"""Offline adapter checks. Run from the repository root after sourcing the workspace."""
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

import compare_grasps as tool


def snapshot():
    header = NS(frame_id="camera", stamp=1)
    image = dict(header=header, height=2, width=3)
    # Padded rows; a target pixel, invalid depths, and two background points.
    depth = NS(**image, encoding="16UC1", is_bigendian=False, step=8,
               data=np.array([1000, 1000, 0, 222, 0, 500, 2500, 222], np.uint16).tobytes())
    mask = NS(**image, encoding="mono8", step=4, data=bytes([255, 0, 0, 7, 0, 0, 0, 7]))
    info = NS(**image, k=[2., 0., 0., 0., 2., 0., 0., 0., 1.])
    return depth, info, mask


class ComparisonTest(unittest.TestCase):
    def test_target_and_padding_removed(self):
        np.testing.assert_allclose(tool.background(*snapshot()), [[.5, 0, 1], [.25, .25, .5]])
        np.testing.assert_allclose(tool.background(*snapshot(), limits=(.1, .8)), [[.25, .25, .5]])

    def test_no_background_is_not_free_space(self):
        depth, info, mask = snapshot()
        mask.data = bytes([255] * 8)
        with self.assertRaises(ValueError):
            tool.background(depth, info, mask)

    def test_stamp_mismatch(self):
        depth, info, mask = snapshot()
        mask.header = NS(frame_id="camera", stamp=2)
        with self.assertRaises(ValueError):
            tool.background(depth, info, mask)

    def test_camera_frame_and_orientation(self):
        poses = np.stack([np.eye(4), np.eye(4)])
        poses[1, 0, 3] = .2
        tf = NS(translation=NS(x=1, y=2, z=3),
                rotation=NS(x=0, y=0, z=2**-.5, w=2**-.5))
        converted = tool.to_camera(poses, tf)
        np.testing.assert_allclose(converted[:, :3, 3], [[1, 2, 3], [1, 2.2, 3]])
        np.testing.assert_allclose(converted[1, :3, 0], [0, 1, 0], atol=1e-7)
        self.assertEqual(poses[1, 0, 3], .2)

    def test_summary_preserves_ranks(self):
        for keep, expected in (([False, True], "2"), ([True, True], "1"), ([False, False], "none")):
            out = StringIO()
            with redirect_stdout(out):
                tool.summary(np.stack([np.eye(4)] * 2), np.array(keep))
            self.assertIn("best remaining rank: " + expected, out.getvalue())
            self.assertEqual(out.getvalue().count("DROP"), keep.count(False))

    def test_official_function_arguments_and_order(self):
        calls = []

        def fake_filter(**kw):
            calls.append(kw)
            return np.array([False, True])

        mesh = NS(faces=[1])
        stubs = {
            "trimesh": NS(sample=NS(sample_surface=lambda m, n: (np.zeros((n, 3)), None))),
            "graspgenx.x_grippers": NS(resolve_gripper_info=lambda name: NS(collision_mesh=mesh)),
            "graspgenx.serving.types": NS(SweepVolumeParams=NS(from_gripper_config=lambda name:
                NS(to_dict=lambda: dict(fingertip_depth=.13)))),
            "graspgenx.utils.collision_filter": NS(filter_colliding_grasps=fake_filter),
        }
        poses = np.stack([np.eye(4), np.eye(4)])
        poses[1, 0, 3] = .2
        with tempfile.TemporaryDirectory() as temp, patch.dict(sys.modules, stubs):
            src, dst = Path(temp)/"in.npz", Path(temp)/"out.npz"
            np.savez(src, scene=np.ones((9000, 3)), poses=poses)
            tool.official_filter(src, dst)
            with np.load(dst) as data:
                np.testing.assert_array_equal(data["keep"], [False, True])
                self.assertEqual(float(data["tip"]), .13)
        self.assertEqual(calls[0]["scene_pc"].shape, (8192, 3))
        self.assertEqual(calls[0]["gripper_surface_points"].shape, (2000, 3))
        np.testing.assert_array_equal(calls[0]["grasp_poses"], poses)
        self.assertEqual(calls[0]["collision_threshold"], .02)


if __name__ == "__main__":
    unittest.main()
