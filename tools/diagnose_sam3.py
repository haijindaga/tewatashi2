"""Check saved compare_sam3 RGBs without replaying bags, ROS or changing thresholds.

Reference: jikkenn1/src/panda_handover/segmentation.py infer_sam3_prompts,
transformers v5.20.2 image_processing_sam3.py post_process_instance_segmentation.
"""
import argparse
import csv
import json
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from PIL import Image

PROMPTS = ("mug", "mug body", "mug_body", "body", "mug handle", "mug_handle", "rim of the mug")


def iou(a, b):
    union = np.count_nonzero(a | b)
    return float(np.count_nonzero(a & b) / union) if union else None


def saved(folder):
    with (folder/"results.csv").open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    masks = {}
    for row in rows:
        if row["status"] != "ok":
            continue
        path = folder / f"{row['mode']}_{int(row['number']):02}.png"
        with Image.open(path) as img:
            mask = np.asarray(img.convert("L")) > 0
        if mask.sum() != int(row["pixels"]):
            raise ValueError(f"pixel count mismatch: {path}")
        masks[row["mode"], row["prompt"]] = mask
    print(folder.name, "saved masks: pixel counts OK")
    for prompt in ("mug", "mug body", "rim of the mug"):
        a = masks.get(("box", prompt))
        if a is None:
            continue
        for mode, name in (("box", "mug handle"), ("text", "mug handle"), ("text", "mug")):
            b = masks.get((mode, name))
            if b is not None:
                print(f"  IoU box/{prompt} vs {mode}/{name}: {iou(a,b):.3f}")
    return masks


def score_details(output):
    # Match the library's arithmetic, including FP16 rounding at the cutoff.
    query = output.pred_logits.sigmoid()
    presence = output.presence_logits
    combined = query if presence is None else query * presence.sigmoid()
    if not combined.isfinite().all():
        raise ValueError("non-finite SAM3 scores")
    return (float(query.max()), None if presence is None else float(presence.sigmoid().item()),
            float(combined.max()), int(combined.argmax()))


def evaluate(model, processor, device, image, cached, dest, original, prompts=PROMPTS, box=None):
    import torch
    if box is not None and cached:
        raise ValueError("Box prompts require the direct image processor")
    options = {} if box is None else dict(input_boxes=[[box]], input_boxes_labels=[[1]])
    inputs = processor(images=image, return_tensors="pt").to(device)
    sizes = inputs["original_sizes"].tolist()
    with torch.inference_mode():
        if cached:
            vision = model.get_vision_features(pixel_values=inputs.pixel_values)
        for index, prompt in enumerate(prompts, 1):
            if cached:
                tokens = processor(text=prompt, return_tensors="pt").to(device)
                output = model(vision_embeds=vision, **tokens)
            else:
                tokens = processor(images=image, text=prompt, return_tensors="pt", **options).to(device)
                output = model(**tokens)
            q, p, score, best = score_details(output)
            result = processor.post_process_instance_segmentation(
                output, threshold=.5, mask_threshold=.5, target_sizes=sizes)[0]
            n = len(result["scores"])
            if bool(n) != (score > .5):
                raise ValueError("score disagrees with installed postprocessor; check version")
            # Resize only the top hypothesis for inspection when below threshold.
            # It is NOT counted as a detection.
            top = SimpleNamespace(**{k: getattr(output, k)[:, best:best+1]
                                     for k in ("pred_logits", "pred_masks", "pred_boxes")},
                                  presence_logits=output.presence_logits)
            mask = processor.post_process_instance_segmentation(
                top, threshold=-1., mask_threshold=.5, target_sizes=sizes)[0]["masks"][0]
            mask = mask.cpu().numpy().astype(bool)
            # Space and underscore variants otherwise overwrite one another.
            stem = f"{index:02}_" + prompt.replace(" ", "-")
            label = "detected" if n else "below_threshold"
            Image.fromarray(mask).save(dest / f"{stem}_{label}.png")
            if n:
                union = result["masks"].bool().any(0).cpu().numpy()
                Image.fromarray(union).save(dest / f"{stem}_union.png")
            old = original.get(("box" if box is not None else "text", prompt))
            yield dict(prompt=prompt, stem=stem, input_ids=tokens["input_ids"][0].tolist(),
                       query_max=q, presence=p, max_score=score, count=n,
                       top_pixels=int(mask.sum()), union_pixels=int(union.sum()) if n else 0,
                       iou_saved=iou(old, mask) if old is not None else None)


def render_comparisons(diagnostic):
    """Rebuild a sheet per view from the original RGB and existing diagnostic masks."""
    from PIL import ImageDraw, ImageFont

    methods = ("direct_fp32", "cached_fp32", "direct_fp16", "cached_fp16")
    prompts = PROMPTS
    manifest = diagnostic/"prompts.json"
    if manifest.exists():
        prompts = json.loads(manifest.read_text(encoding="utf-8"))
        methods = ("direct_fp32", "box_fp32", "cached_fp32", "direct_fp16", "cached_fp16")
    with (diagnostic/"scores.csv").open(encoding="utf-8") as f:
        rows = {(r["bag"], r["method"], r["prompt"]): r for r in csv.DictReader(f)}
    if not rows:
        raise SystemExit(f"No completed prompts in {diagnostic}")

    def font(size):
        try:
            return ImageFont.truetype("DejaVuSans.ttf", size)
        except OSError:
            return ImageFont.load_default()

    title, heading, small = font(27), font(21), font(16)
    for bag in sorted({key[0] for key in rows}):
        if Path(bag).name != bag or bag in ("", ".", ".."):
            raise ValueError("invalid bag name")
        source = diagnostic.parent/bag
        with Image.open(source/"rgb.png") as img:
            image = img.convert("RGB")
        full = (0, 0, *image.size)
        crop = full
        if (source/"text_01.png").is_file():
            with Image.open(source/"text_01.png") as mug:
                bounds = mug.getbbox()
            if bounds:
                l, t, r, b = bounds
                pad = max(20, max(r-l, b-t)//4)
                crop = (max(0, l-pad), max(0, t-pad), min(image.width, r+pad), min(image.height, b+pad))

        def render(view, filename):
            left = 350 if "box_fp32" in methods else 250
            board = Image.new("RGB", (left+345*len(methods), 164+230*len(prompts)), "#101c2a")
            draw = ImageDraw.Draw(board)
            draw.text((22, 15), f"SAM 3   /   {bag}", font=title, fill="white")
            for x, label, color in [(22, "Best detection", "#45e4ac"),
                                    (230, "Additional detections", "#72baff"),
                                    (509, "Below threshold (not detected)", "#ffbd62")]:
                draw.text((x, 68), label, font=small, fill=color)
            draw.text((960, 68), "Score cutoff > 0.5     |     n = detections", font=small, fill="white")
            draw.text((22, 114), "Text prompt", font=heading, fill="white")
            for col, method in enumerate(methods):
                x = left + col*345
                kind, precision = method.split("_")
                name = "Text + Box" if kind == "box" else kind.title()
                draw.text((x, 114), f"{name}   /   {precision.upper()}", font=heading, fill="white")
            for index, prompt in enumerate(prompts, 1):
                y = 154 + (index-1)*230
                draw.line((18, y, board.width-20, y), fill="#34485a")
                draw.text((22, y+75), f"{index:02}", font=small, fill="#9aafc4")
                face = heading if draw.textlength(prompt, font=heading) < left-32 else small
                draw.text((22, y+105), prompt, font=face, fill="white")
                for col, method in enumerate(methods):
                    x = left + col*345
                    row = rows.get((bag, method, prompt))
                    if row is None:
                        draw.text((x, y+100), "Not run", font=small, fill="#9aafc4")
                        continue
                    n = int(row["count"])
                    stem = row["stem"]
                    if Path(stem).name != stem:
                        raise ValueError("invalid mask name")
                    def read_mask(suffix):
                        with Image.open(diagnostic/bag/method/f"{stem}_{suffix}.png") as m:
                            if m.size != image.size:
                                raise ValueError(f"RGB/mask size mismatch: {m.filename}")
                            return m.convert("L")

                    top = read_mask("detected" if n else "below_threshold")
                    total = read_mask("union") if n > 1 else top
                    tile = image.crop(view)
                    color = "#45e4ac" if n else "#ffbd62"
                    alpha = top.crop(view)
                    if n > 1:
                        from PIL import ImageChops
                        extra = ImageChops.subtract(total.crop(view), alpha)
                        tile.paste("#4298ff", (0, 0, *tile.size), extra.point(lambda v: v*.6))
                    tile.paste(color, (0, 0, *tile.size), alpha.point(lambda v: v*.55))
                    tile.thumbnail((326, 180))
                    board.paste(tile, (x+(326-tile.width)//2, y+8+(180-tile.height)//2))
                    note = ""
                    if not top.getbbox():
                        note = "   empty"
                    if view != full and total.getbbox():
                        l, t, r, b = total.getbbox()
                        if l < view[0] or t < view[1] or r > view[2] or b > view[3]:
                            note += "   cropped"
                    label = f"{float(row['max_score']):.5f}    n={n}{note}"
                    draw.text((x+6, y+196), label, font=small, fill=color)
            out = diagnostic/bag/filename
            board.save(out)
            print("Saved", out)

        render(crop, "comparison.png")
        if crop != full:
            render(full, "comparison_full.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", nargs="?", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--masks-only", action="store_true")
    mode.add_argument("--all-prompts", action="store_true",
                      help="use the original 10 prompts and repeat the original FP32 box condition")
    mode.add_argument("--comparison-only", action="store_true",
                      help="render saved diagnostic scores and masks without running SAM 3")
    args = parser.parse_args()
    root = Path.home()/"sam3_comparisons"
    if args.comparison_only:
        base = args.run or root
        pattern = "diagnostic-*/scores.csv" if args.run else "*/diagnostic-*/scores.csv"
        scores = base/"scores.csv" if (base/"scores.csv").is_file() else max(
            base.glob(pattern), key=lambda p: p.parent.name, default=None)
        if scores is None:
            raise SystemExit(f"No diagnostic scores.csv under {base}. Run diagnosis first.")
        render_comparisons(scores.parent)
        return
    run = args.run or max((d for d in root.iterdir() if list(d.glob("*/results.csv"))), default=None)
    if not run:
        raise SystemExit("No saved results found")
    print("Comparing", run)
    inputs = {}
    for csv_file in sorted(run.glob("*/results.csv")):
        folder = csv_file.parent
        inputs[folder] = saved(folder)
    if not inputs:
        raise SystemExit("Specify a run directory containing <bag>/results.csv")
    if args.masks_only:
        return
    import torch
    import transformers
    from transformers import Sam3Model, Sam3Processor

    if not torch.cuda.is_available():
        raise SystemExit("CUDA required to reproduce the FP16 comparison")
    root_out = run / datetime.now().strftime("diagnostic-%Y%m%d-%H%M%S-%f")
    root_out.mkdir()
    prompts = PROMPTS
    if args.all_prompts:
        # Use the original list directly, including order and exact spelling.
        from compare_sam3 import PROMPTS as prompts
        (root_out/"prompts.json").write_text(json.dumps(prompts, indent=2), encoding="utf-8")
    print("Output", root_out, "transformers", transformers.__version__, "torch", torch.__version__)
    processor = Sam3Processor.from_pretrained("facebook/sam3", local_files_only=True)
    model = Sam3Model.from_pretrained("facebook/sam3", dtype=torch.float32, local_files_only=True)
    model.eval()
    with (root_out/"scores.csv").open("w", newline="", encoding="utf-8") as f:
        writer = None
        for precision, dtype in (("fp32", torch.float32), ("fp16", torch.float16)):
            model.to(device="cuda", dtype=dtype)
            for folder, original in inputs.items():
                with Image.open(folder/"rgb.png") as source:
                    image = source.convert("RGB")
                cases = [("direct", None), ("cached", None)]
                if args.all_prompts and precision == "fp32":
                    # Reuse the exact reference box even if the current mask changes.
                    box = json.loads((folder/"run.json").read_text(encoding="utf-8"))["box_xyxy"]
                    if box is None:
                        print(folder.name, "no original box; skipping box prompts")
                    else:
                        cases.append(("box", box))
                for kind, box in cases:
                    method = kind + "_" + precision
                    dest = root_out/folder.name/method
                    dest.mkdir(parents=True)
                    space_ids = None
                    for measures in evaluate(model, processor, "cuda", image, kind == "cached",
                                             dest, original, prompts, box):
                        row = dict(bag=folder.name, method=method, **measures)
                        if writer is None:
                            writer = csv.DictWriter(f, fieldnames=list(row))
                            writer.writeheader()
                        writer.writerow(row)
                        f.flush()
                        print(folder.name, method, measures["prompt"],
                              f"score={measures['max_score']:.5f} count={measures['count']}", flush=True)
                        if measures["prompt"] == "mug body":
                            space_ids = measures["input_ids"]
                        elif measures["prompt"] == "mug_body":
                            print("mug body vs mug_body: identical input_ids =",
                                  space_ids == measures["input_ids"], flush=True)
    render_comparisons(root_out)


if __name__ == "__main__":
    main()
