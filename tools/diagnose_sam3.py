"""Check saved compare_sam3 RGBs without replaying bags, ROS or changing thresholds.

Reference: jikkenn1/src/panda_handover/segmentation.py infer_sam3_prompts,
transformers v5.20.2 image_processing_sam3.py post_process_instance_segmentation.
"""
import argparse
import csv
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


def evaluate(model, processor, device, image, cached, dest, original):
    import torch
    inputs = processor(images=image, return_tensors="pt").to(device)
    sizes = inputs["original_sizes"].tolist()
    with torch.inference_mode():
        if cached:
            vision = model.get_vision_features(pixel_values=inputs.pixel_values)
        for index, prompt in enumerate(PROMPTS, 1):
            if cached:
                tokens = processor(text=prompt, return_tensors="pt").to(device)
                output = model(vision_embeds=vision, **tokens)
            else:
                tokens = processor(images=image, text=prompt, return_tensors="pt").to(device)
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
            old = original.get(("text", prompt))
            yield dict(prompt=prompt, stem=stem, input_ids=tokens["input_ids"][0].tolist(),
                       query_max=q, presence=p, max_score=score, count=n,
                       top_pixels=int(mask.sum()), union_pixels=int(union.sum()) if n else 0,
                       iou_saved=iou(old, mask) if old is not None else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", nargs="?", type=Path)
    parser.add_argument("--masks-only", action="store_true")
    args = parser.parse_args()
    root = Path.home()/"sam3_comparisons"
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
                for cached in (False, True):
                    method = ("cached_" if cached else "direct_") + precision
                    dest = root_out/folder.name/method
                    dest.mkdir(parents=True)
                    space_ids = None
                    for measures in evaluate(model, processor, "cuda", image, cached, dest, original):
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


if __name__ == "__main__":
    main()
