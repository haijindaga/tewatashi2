#!/usr/bin/env python3
"""Offline SAM3 mug prompts. No ROS node, network access, robot or grasp planning.
Refs: transformers v5.20.2 Sam3Processor, Humble rosbag2_py, tewatashi sam3_server.
"""
import argparse
import csv
import datetime
import json
from pathlib import Path
import shutil
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont

PROMPTS = (
    "mug", "mug handle", "mug body", "rim of the mug", "bottom of the mug",
    "middle part of the mug", "middle third of the mug body",
    "lower half of the mug body", "graspable part of the mug", "mug body excluding the handle",
)
COLOR = "/camera/camera/color/image_raw"
DEPTH = "/camera/camera/aligned_depth_to_color/image_raw"
INFO = "/camera/camera/aligned_depth_to_color/camera_info"


def frame(folder):
    """First complete RGB-D pair within 50 ms in a stationary recording."""
    import rosbag2_py as rb
    import yaml
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image as RosImage, CameraInfo
    from tewatashi_perception.sam3_server import image_to_rgb
    from tewatashi_perception.grasp_utils import depth_to_meters

    meta = yaml.safe_load((folder / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    with tempfile.TemporaryDirectory() as tmp:
        if meta.get("compression_format") and str(meta.get("compression_mode")).lower() == "file":
            # Humble may decompress alongside the source. Keep the original untouched.
            folder = Path(shutil.copytree(folder, Path(tmp) / "bag"))
        reader = rb.SequentialCompressionReader() if meta.get("compression_format") else rb.SequentialReader()
        reader.open(rb.StorageOptions(uri=str(folder), storage_id=meta["storage_identifier"]),
                    rb.ConverterOptions("", ""))
        latest = {}
        while reader.has_next():
            topic, data, _ = reader.read_next()
            if topic not in (COLOR, DEPTH, INFO):
                continue
            latest[topic] = deserialize_message(data, CameraInfo if topic == INFO else RosImage)
            if len(latest) < 3:
                continue
            rgb, depth, info = (latest[t] for t in (COLOR, DEPTH, INFO))
            stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in (rgb, depth)]
            if abs(stamps[0]-stamps[1]) > 50_000_000:
                continue
            if len({(m.width, m.height) for m in (rgb, depth, info)}) != 1 or depth.is_bigendian:
                raise ValueError("Expected aligned little-endian depth and matching RGB/CameraInfo")
            meters = depth_to_meters(depth.data, depth.encoding, depth.height, depth.width, depth.step)
            return Image.fromarray(image_to_rgb(rgb)), meters, list(info.k), stamps
    raise ValueError(f"No synchronized RGB-D + CameraInfo in {folder}")


class Inference:
    def __init__(self):
        import torch
        import transformers
        from transformers import Sam3Model, Sam3Processor

        self.torch = torch
        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        self.processor = Sam3Processor.from_pretrained("facebook/sam3", local_files_only=True)
        self.model = Sam3Model.from_pretrained("facebook/sam3", dtype=torch.float32,
                                               local_files_only=True).to(self.device).eval()
        self.meta = dict(model="facebook/sam3", revision=getattr(self.model.config, "_commit_hash", None),
                         device=self.device, torch=torch.__version__, transformers=transformers.__version__,
                         score_threshold=0.5, mask_threshold=0.5)

    def __call__(self, image, prompt, box):
        opts = {} if box is None else dict(input_boxes=[[box]], input_boxes_labels=[[1]])
        inputs = self.processor(images=image, text=prompt, return_tensors="pt", **opts).to(self.device)
        with self.torch.inference_mode():
            result = self.processor.post_process_instance_segmentation(
                self.model(**inputs), threshold=0.5, mask_threshold=0.5,
                target_sizes=inputs["original_sizes"].tolist())[0]
        scores = result["scores"]
        if not len(scores):
            return None, None, 0
        i = int(scores.argmax())
        mask = result["masks"][i].cpu().numpy() > 0
        return mask if mask.any() else None, float(scores[i]), len(scores)


def middle_box(mask):
    y, x = np.nonzero(mask)
    a, b = int(y.min()), int(y.max()) + 1
    return [int(x.min()), a+(b-a)//3, int(x.max())+1, b-(b-a)//3]


def middle_geometry(depth, k, body, mug):
    """Upright mug on the dominant local plane. Return observed surface pixels only."""
    if min(k[0], k[4]) <= 0:
        raise ValueError("invalid intrinsics")
    valid = (depth > .05) & (depth < 2.)
    yy, xx = np.indices(depth.shape, dtype=np.float32)
    xyz = np.stack(((xx-k[2])*depth/k[0], (yy-k[5])*depth/k[4], depth), -1)
    y, x = np.nonzero(mug)
    pad = max(int(np.ptp(x)), int(np.ptp(y)), 60)
    window = ((xx >= x.min()-pad) & (xx <= x.max()+pad) &
              (yy >= y.min()-pad) & (yy <= y.max()+pad))
    background = xyz[window & valid & ~mug]
    if len(background) < 200:
        raise ValueError("insufficient table points")
    rng = np.random.default_rng(0)
    pts = background[rng.choice(len(background), min(5000, len(background)), replace=False)]
    # RANSAC with a 5 mm plane tolerance, then refit the inliers using SVD.
    a, b, c = pts[rng.integers(len(pts), size=(3, 160))]
    n = np.cross(b-a, c-a)
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
    hits = np.abs(pts @ n.T - (n*a).sum(1)) < .005
    hits[:, np.linalg.norm(n, axis=1) < .99] = False
    inliers = pts[hits[:, hits.sum(0).argmax()]]
    if len(inliers) < .3*len(pts):
        raise ValueError("dominant table plane not found")
    center = inliers.mean(0)
    normal = np.linalg.svd(inliers-center, full_matrices=False)[2][-1]
    if normal @ center > 0:
        normal = -normal
    h = (xyz-center) @ normal
    use = body & mug & valid & (h > .003)
    if use.sum() < 50:
        raise ValueError("insufficient visible body depth")
    lo, hi = np.percentile(h[use], [5, 95])
    if lo > .06 or hi-lo < .02 or hi > .35:
        raise ValueError("check plane, body mask or mug height")
    band = use & (h >= lo+(hi-lo)/3) & (h <= hi-(hi-lo)/3)
    if not band.any():
        raise ValueError("no depth in the central band")
    return band, dict(inlier_fraction=len(inliers)/len(pts), height_m=[float(lo), float(hi)],
                      normal=normal.tolist(), center_m=center.tolist())


def report(folder, image, depth, k, stamps, infer):
    folder.mkdir(parents=True, exist_ok=False)
    image.save(folder / "rgb.png")
    rows, masks = [], {}
    meta = dict(infer.meta, timestamps_ns=stamps, intrinsics=k)
    for mode in ("text", "box"):
        if mode == "box":
            anchor = masks["text", 3]
            meta["box_source"] = "mug body"
            if anchor is None:
                anchor = masks["text", 1]
                meta["box_source"] = "mug (fallback)"
            box = middle_box(anchor) if anchor is not None else None
            meta["box_xyxy"] = box
        else:
            box = None
        for i, prompt in enumerate(PROMPTS, 1):
            print(folder.name, mode, prompt, flush=True)
            status, mask, score, count = "no detection", None, None, 0
            if mode == "box" and box is None:
                status = "no box anchor"
            else:
                try:
                    mask, score, count = infer(image, prompt, box)
                    if mask is not None:
                        status = "ok"
                except Exception as exc:
                    status = "inference error"
                    meta.setdefault("errors", {})[f"{mode}_{i}"] = str(exc)
                    print(f"ERROR: {exc}", flush=True)
            masks[mode, i] = mask
            if mask is not None:
                Image.fromarray(mask).save(folder / f"{mode}_{i:02}.png")
            rows.append(dict(mode=mode, number=i, prompt=prompt, status=status,
                             score=score, candidates=count,
                             pixels=int(mask.sum()) if mask is not None else 0))
    mug, body = masks["text", 1], masks["text", 3]
    band = None
    if mug is not None and body is not None:
        try:
            band, meta["geometry"] = middle_geometry(depth, k, body, mug)
            Image.fromarray(band).save(folder / "geometry.png")
        except ValueError as exc:
            meta["geometry_skip"] = str(exc)
    else:
        meta["geometry_skip"] = "requires mug and mug body"
    for row in rows:
        m = masks[row["mode"], row["number"]]
        row["iou_mug"] = None if m is None or mug is None else float((m & mug).sum()/(m | mug).sum())
        row["iou_band"] = None if m is None or band is None else float((m & band).sum()/(m | band).sum())
    with (folder / "results.csv").open("w", newline="", encoding="utf-8") as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (folder / "run.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    sheet(folder, image, rows, masks, band, meta)
    return not meta.get("errors") and box is not None and band is not None


def sheet(folder, image, rows, masks, band, meta):
    # Same crop for every panel. Raw full-frame masks are saved separately.
    crop = (0, 0, *image.size)
    mug = masks["text", 1]
    if mug is not None:
        y, x = np.nonzero(mug)
        pad = max(20, int(.25*max(np.ptp(x), np.ptp(y))))
        crop = (max(0, int(x.min())-pad), max(0, int(y.min())-pad),
                min(image.width, int(x.max())+pad+1), min(image.height, int(y.max())+pad+1))
    sheet = Image.new("RGB", (1100, 12*190+12), "#102031")
    draw = ImageDraw.Draw(sheet)
    def font(size):
        try:
            return ImageFont.truetype("DejaVuSans.ttf", size)
        except OSError:
            return ImageFont.load_default()
    big, normal = font(23), font(16)
    draw.text((24, 20), "SAM 3   /   " + folder.name, font=big, fill="white")
    draw.text((24, 67), "Box source: " + meta["box_source"], font=normal, fill="#ffd16a")
    draw.text((24, 102), "Scores are model confidence.", font=normal, fill="#bdd2e1")
    draw.text((24, 129), "All views use the same crop.", font=normal, fill="#bdd2e1")

    def panel(x, y, title, mask=None, box=None):
        tile = image.crop(crop)
        if mask is not None:
            alpha = Image.fromarray(mask.astype(np.uint8)*130).crop(crop)
            tile.paste("#12e9b1", (0, 0, *tile.size), alpha)
        if box is not None:
            x0, y0, x1, y1 = box
            ImageDraw.Draw(tile).rectangle((x0-crop[0], y0-crop[1], x1-crop[0]-1, y1-crop[1]-1),
                                           outline="#ffb72c", width=2)
        tile.thumbnail((338, 150))
        sheet.paste(tile, (x+(338-tile.width)//2, y+30))
        draw.text((x, y+4), title, font=normal, fill="white")

    panel(380, 0, "RGB / central image box", box=meta["box_xyxy"])
    panel(740, 0, "3D middle third" if band is not None else "3D unavailable (see run.json)", band)
    for i, prompt in enumerate(PROMPTS, 1):
        y = 190*i
        draw.line((20, y, 1080, y), fill="#314657")
        draw.text((24, y+46), f"{i:02}", font=big, fill="#52e5bf")
        draw.text((24, y+87), prompt, font=normal, fill="white")
        for j, mode in enumerate(("text", "box")):
            row = rows[j*10+i-1]
            value = f"{row['score']:.3f}" if row["status"] == "ok" else row["status"]
            panel(380+360*j, y, ("Text" if j == 0 else "Text + box") + "   /   " + value,
                  masks[mode, i], meta["box_xyxy"] if j else None)
    draw.text((24, 2115), "Green = best predicted mask or geometric reference. Orange = positive prompt box.",
              font=normal, fill="#bdd2e1")
    draw.text((24, 2150), "3D reference uses valid depth on an upright body above the estimated table. It is not ground truth.",
              font=normal, fill="#bdd2e1")
    sheet.save(folder / "comparison.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="*", type=Path, default=[Path.home()/"bagstest"/n for n in
                                                              ("miginaname", "hidarinaname")])
    parser.add_argument("--out", type=Path, default=Path.home()/"sam3_comparisons")
    args = parser.parse_args()
    dest = args.out / datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    print(f"Output: {dest}", flush=True)
    infer = None
    ok = True
    for bag in args.bags:
        try:
            data = frame(bag)
            if infer is None:
                infer = Inference()
            complete = report(dest / bag.name, *data, infer)
            print(bag.name, "complete" if complete else "partial: check run.json", flush=True)
            ok &= complete
        except Exception as exc:
            ok = False
            print(f"{bag}: {type(exc).__name__}: {exc}", flush=True)
    if not ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
