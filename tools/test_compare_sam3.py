"""Synthetic RGB-D checks, no model or ROS required."""
from contextlib import redirect_stdout
import csv
import io
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from PIL import Image

from compare_sam3 import PROMPTS, middle_box, middle_geometry, report


def scene():
    depth = np.full((180, 240), .6, np.float32)
    body = np.zeros(depth.shape, bool)
    body[45:135, 80:160] = True
    depth[45:135, 80:160] -= np.linspace(.10, .01, 90)[:, None]
    return depth, body, [220., 0., 120., 0., 220., 90., 0., 0., 1.]


class Comparison(unittest.TestCase):
    def test_height_in_3d(self):
        depth, body, k = scene()
        depth[90, 100] = 0
        out, fit = middle_geometry(depth, k, body, body)
        self.assertTrue(out[90, 99])
        self.assertFalse(out[90, 100] or out[50, 99] or out[130, 99])
        self.assertTrue(np.all(body[out]))
        self.assertAlmostEqual(fit["normal"][2], -1.)
        self.assertEqual(middle_box(body), [80, 75, 160, 105])

    def test_no_table(self):
        depth, body, k = scene()
        depth[~body] = 0
        with self.assertRaises(ValueError):
            middle_geometry(depth, k, body, body)

    def run_report(self, folder, infer):
        depth, body, k = scene()
        infer.meta = dict(model="stub")
        with redirect_stdout(io.StringIO()):
            return report(folder, Image.new("RGB", (240, 180)), depth, k, [1, 2], infer)

    def test_same_frame_and_box(self):
        _, body, _ = scene()
        calls = []

        def infer(image, prompt, box):
            calls.append((id(image), prompt, box))
            return body, .9, 1

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)/"test"
            self.assertTrue(self.run_report(folder, infer))
            self.assertEqual(len(set(c[0] for c in calls)), 1)
            self.assertEqual([c[1] for c in calls], list(PROMPTS)*2)
            self.assertEqual([c[2] for c in calls], [None]*10+[[80, 75, 160, 105]]*10)
            with (folder/"results.csv").open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 20)
            self.assertEqual(rows[-1]["iou_mug"], "1.0")
            with Image.open(folder/"comparison.png") as image:
                image.verify()
            self.assertTrue((folder/"geometry.png").is_file())

    def test_missing_object(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)/"test"
            self.assertFalse(self.run_report(folder, lambda *args: (None, None, 0)))
            self.assertIsNone(json.loads((folder/"run.json").read_text())["box_xyxy"])
            with (folder/"results.csv").open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(rows[0]["status"], "no detection")
            self.assertEqual(rows[-1]["status"], "no box anchor")

    def test_failed_box_keeps_text_results(self):
        _, body, _ = scene()

        def infer(image, prompt, box):
            if box:
                raise ValueError("box error")
            return body, .9, 1

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)/"test"
            self.assertFalse(self.run_report(folder, infer))
            self.assertTrue((folder/"text_10.png").is_file())
            self.assertEqual(len(json.loads((folder/"run.json").read_text())["errors"]), 10)


if __name__ == "__main__":
    unittest.main()
