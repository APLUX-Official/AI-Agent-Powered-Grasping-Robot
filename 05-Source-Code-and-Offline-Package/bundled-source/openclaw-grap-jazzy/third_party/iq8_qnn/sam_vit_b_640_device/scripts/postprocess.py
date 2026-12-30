#!/usr/bin/env python3
"""后处理：160×160 logits -> 原图 mask -> 叠加图 + results.json（纯 Python）。

后处理步骤：
  1. 读 outputs/<tag>/decoder/Result_0/low_res_masks.raw（[160,160] float32）；
  2. 双线性放大到 640（等价 torch F.interpolate align_corners=False）；
  3. 裁掉右下补零区，再放大到原图尺寸；
  4. mask = logits > 0，叠红色到原图上，画 box，底部写耗时/精度。

依赖：python3 + numpy + Pillow（板端可直接跑）。
"""
import json
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONTS = ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
         "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")


def font(size=18):
    for p in FONTS:
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def bilinear(source, out_h, out_w):
    """等价 torch F.interpolate(mode='bilinear', align_corners=False)。"""
    h, w = source.shape

    def axis(n_in, n_out):
        scale = n_in / n_out
        src = (np.arange(n_out, dtype=np.float64) + 0.5) * scale - 0.5
        src = np.clip(src, 0, n_in - 1)
        i0 = np.floor(src).astype(np.int64)
        i1 = np.minimum(i0 + 1, n_in - 1)
        return i0, i1, (src - i0)[:, None]

    y0, y1, wy = axis(h, out_h)
    x0, x1, wx = axis(w, out_w)
    wx = wx.T
    top = source[y0][:, x0] * (1 - wx) + source[y0][:, x1] * wx
    bottom = source[y1][:, x0] * (1 - wx) + source[y1][:, x1] * wx
    return top * (1 - wy) + bottom * wy


def restore_mask(raw_path, size, resized, original):
    return restore_logits(np.fromfile(raw_path, np.float32), size, resized, original)


def restore_logits(logits, size, resized, original):
    """160×160 logits -> 640 -> 裁 padding -> 原图尺寸（不阈值，返回 logits）。"""
    logits = logits.reshape(size // 4, size // 4)
    rw, rh = resized
    w, h = original
    return bilinear(bilinear(logits, size, size)[:rh, :rw], h, w)


def netrun_ms(profile_text):
    """从 qnn-profile-viewer 输出里取 Execute Stats (Average) -> NetRun（ms）。"""
    if "Execute Stats" not in profile_text:
        return None
    in_avg = False
    for line in profile_text.splitlines():
        if "Execute Stats (Average)" in line:
            in_avg = True
            continue
        if in_avg and line.strip().startswith("NetRun:"):
            us = float(line.split(":", 1)[1].split()[0])
            return us / 1000.0
    return None


def render(meta, outputs_dir, vis_dir, results_path, timings=None, size=None,
           graph="sam_vit_b_640", device_label="IQ8 (QCS8275)", stage_ms=None):
    """恢复 mask、画叠加图、写 results.json；返回逐图条目。"""
    timings = timings or {}
    size = size or meta["img_size"]
    os.makedirs(vis_dir, exist_ok=True)
    fnt = font(18)
    entries = []

    for s in meta["samples"]:
        tag = s["tag"]
        decoded = os.path.join(outputs_dir, "decoder", f"Result_{s['index']}")
        logits = restore_mask(os.path.join(decoded, "low_res_masks.raw"), size,
                              s["resized"], s["original_size"])
        mask = logits > 0
        iou = float(np.fromfile(os.path.join(decoded, "iou_pred.raw"),
                                np.float32).reshape(-1)[0])

        image = Image.open(s["image"]).convert("RGB")
        w, h = image.size
        picture = np.asarray(image, np.float32) / 255.0
        blended = picture.copy()
        blended[mask] = 0.5 * blended[mask] + 0.5 * np.array([1.0, 0.0, 0.0], np.float32)
        canvas = Image.fromarray((blended * 255).astype(np.uint8))

        x0, y0, x1, y1 = [v / s["scale"] for v in s["box_640"]]
        draw = ImageDraw.Draw(canvas)
        draw.rectangle([x0, y0, x1, y1], outline=(255, 255, 0), width=3)

        total = timings.get(tag, {}).get("total_ms")
        footer = (f"box prompt {s['box_original']}   iou={iou:.4f}   "
                  f"area={int(mask.sum())} px   "
                  + (f"{device_label} qnn-net-run {total:.1f} ms" if total
                     else f"{device_label} qnn-net-run"))
        tw = int(ImageDraw.Draw(canvas).textlength(footer, font=fnt)) + 16
        out = Image.new("RGB", (max(w, tw), h + 28), (0, 0, 0))
        out.paste(canvas, (0, 0))
        ImageDraw.Draw(out).text((8, h + 6), footer, fill=(255, 255, 255), font=fnt)
        path = os.path.join(vis_dir, f"{tag}.jpg")
        out.save(path, quality=92)

        entry = {"tag": tag, "image": s["image"], "output": path,
                 "box_original": s["box_original"], "box_640": s["box_640"],
                 "iou_pred": round(iou, 4), "mask_area_px": int(mask.sum()),
                 "graph_ms": timings.get(tag, {}).get("graph_ms"),
                 "inference_ms": timings.get(tag, {}).get("inference_ms"),
                 "total_ms": total}
        entries.append(entry)
        print(f"{tag}: iou={iou:.4f} area={int(mask.sum())} ", flush=True)

    graph_ms = [e["graph_ms"] for e in entries if e.get("graph_ms")]
    average = round(sum(graph_ms) / len(graph_ms), 3) if graph_ms else None
    report = {"graph": graph, "device": device_label, "input_shape": [1, size, size, 3],
              "layout": "NHWC float32", "graphs_ms_average": average,
              "images": entries}
    if stage_ms:
        report["stage_ms_average"] = stage_ms
    with open(results_path, "w") as f:
        json.dump(report, f, indent=2)
    print(f"-> {results_path}", flush=True)
    return entries
