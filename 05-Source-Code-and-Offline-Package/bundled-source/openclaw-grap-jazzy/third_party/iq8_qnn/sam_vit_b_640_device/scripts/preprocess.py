#!/usr/bin/env python3
"""前处理：图片 + box -> qnn-net-run 的 native raw（纯 Python，可在板端直接跑）。

ctx native IO：
    image   FLOAT_32 [1,640,640,3]  NHWC
    box     FLOAT_32 [1,1,4]        xyxy，640 坐标系

图像预处理 = 官方 SAM 的 ResizeLongestSide + 归一化：
  最长边双线性缩放到 640（保比例）→ ImageNet mean/std 归一化
  → 右下补零到 640×640 → NHWC float32。
box 用同一个 scale 从原图坐标映射到 640 空间，并 clip 到 [0,640]。

依赖：python3 + numpy + Pillow（板端没有 torch，也不依赖）。
与 torch 版逐位一致（dataset 图像上 np.array_equal 全部 True）。

单独使用：
  python3 scripts/preprocess.py [--imgs DIR] [--out DIR] [--size 640]
"""
import argparse
import json
import os
import sys

import numpy as np
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MEAN = np.array([123.675, 116.28, 103.53], dtype=np.float32)
STD = np.array([58.395, 57.12, 57.375], dtype=np.float32)
IMG_EXTS = {".jpg", ".jpeg", ".png", ".bmp"}

# 每张图的 box prompt（原图坐标，xyxy）；没有登记时用整幅图作为 prompt
BOXES = {
    "dog": [20, 230, 420, 530],
    "groceries": [365, 163, 449, 343],
    "truck": [75, 275, 1725, 850],
}


def prepare_inputs(image, box, size=640):
    w, h = image.size
    scale = size / max(w, h)
    rw, rh = int(w * scale + .5), int(h * scale + .5)
    pixels = np.asarray(image.resize((rw, rh), Image.Resampling.BILINEAR), np.float32)
    padded = np.zeros((size, size, 3), np.float32)
    padded[:rh, :rw] = (pixels - MEAN) / STD
    box_640 = [round(float(min(max(v * scale, 0.0), size)), 2) for v in box]
    return padded, box_640, (rw, rh), scale


def preprocess(imgs_dir=None, out_dir=None, size=640, images=None, boxes=None,
               list_prefix=""):
    """生成全部 native raw + input_list.txt + meta.json，返回 meta dict。

    images 为空时处理 imgs_dir 下全部图片（按文件名排序）。
    """
    imgs_dir = imgs_dir or os.path.join(ROOT, "imgs")
    out_dir = out_dir or os.path.join(ROOT, "inputs")
    boxes = dict(BOXES, **(boxes or {}))
    os.makedirs(out_dir, exist_ok=True)

    if images:
        names = [n for n in images]
    else:
        names = sorted(p for p in os.listdir(imgs_dir)
                       if os.path.splitext(p)[1].lower() in IMG_EXTS)
    if not names:
        raise FileNotFoundError(f"no images in {imgs_dir}")

    lines, samples = [], []
    prefix = list_prefix.rstrip("/")
    for i, name in enumerate(names):
        path = os.path.join(imgs_dir, name)
        tag = os.path.splitext(name)[0]
        image = Image.open(path).convert("RGB")
        w, h = image.size

        box_original = [float(v) for v in boxes.get(tag, [0, 0, w, h])]
        x, box, (rw, rh), scale = prepare_inputs(image, box_original, size)

        image_file = f"{tag}_image.raw"
        box_file = f"{tag}_box.raw"
        x.astype(np.float32).tofile(os.path.join(out_dir, image_file))
        np.asarray(box, np.float32).reshape(1, 1, 4).tofile(os.path.join(out_dir, box_file))
        lines.append(os.path.join(prefix, image_file) if prefix
                     else os.path.join(out_dir, image_file))

        samples.append({"index": i, "tag": tag, "image": path,
                        "original_size": [w, h], "scale": scale,
                        "resized": [rw, rh], "pad": [size - rw, size - rh],
                        "box_original": box_original, "box_640": box,
                        "image_raw": os.path.join(out_dir, image_file),
                        "box_raw": os.path.join(out_dir, box_file)})
        print(f"[{i}] {name} {w}x{h} -> {rw}x{rh} box_640={box} "
              f"image={x.shape}{x.dtype}", flush=True)

    with open(os.path.join(out_dir, "input_list.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    meta = {"img_size": size, "layout": "NHWC", "dtype": "float32",
            "samples": samples}
    with open(os.path.join(out_dir, "meta.json"), "w") as f:
        json.dump(meta, f, indent=2)
    print(f"-> {out_dir}  ({len(names)} samples)", flush=True)
    return meta


def main():
    ap = argparse.ArgumentParser(description="SAM 640 前处理（native raw）")
    ap.add_argument("--imgs", default=os.path.join(ROOT, "imgs"))
    ap.add_argument("--out", default=os.path.join(ROOT, "inputs"))
    ap.add_argument("--size", type=int, default=640)
    ap.add_argument("--list-prefix", default="", help="input_list 里的目录前缀")
    a = ap.parse_args()
    preprocess(a.imgs, a.out, a.size, None, None, a.list_prefix)


if __name__ == "__main__":
    sys.exit(main())
