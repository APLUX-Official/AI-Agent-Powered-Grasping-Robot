#!/usr/bin/env python3
"""前处理：图片 + caption -> qnn-net-run 的 native raw（纯 Python，可在板端直接跑）。

ctx native IO（groundingdino_qcs8550_fp16.qnn248.ctx.bin.io.json）：
    image                      FLOAT_16 [1,640,640,3]  NHWC
    input_ids                  INT_32   [1,64]
    attention_mask             INT_32   [1,64]
    token_type_ids             INT_32   [1,64]
    position_ids               INT_32   [1,64]
    text_self_attention_masks  BOOL_8   [1,64,64]

图像预处理 = 官方 HF `GroundingDinoImageProcessor(size={"height":640,"width":640})`：
  直接 resize 到 640x640（resample=2 双线性、不保比例、不 padding）→ /255
  → ImageNet mean/std 归一化 → NHWC fp16。
文本预处理 = 官方语义的 BERT tokenizer（小写 + 补 "."，truncation 到 64）+ 官方
  `generate_masks_with_special_tokens_and_transfer_map`，由 `text_preprocess.py`
  用纯 Python + numpy 实现（无 torch/transformers），词表读 `bert_tokenizer/vocab.txt`。

依赖：python3 + numpy + Pillow（IQ8 板端没有 torch/transformers，也不依赖）。
与官方逐元素一致：文本 5 个张量差 = 0，image 差 9.7e-4 = fp16 存储量化上界。

单独使用：
  python3 scripts/preprocess.py [--imgs DIR] [--out DIR] [--caption "cat . dog ."]
"""
import argparse
import json
import os
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from text_preprocess import encode_caption, load_vocab  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)
DEV_ORDER = ["image", "input_ids", "attention_mask", "token_type_ids",
             "position_ids", "text_self_attention_masks"]
IMG_EXTS = {".jpg", ".jpeg", ".png", ".bmp"}


def pixel_values(image, size):
    """官方 resize+归一化，返回 HWC float32（NHWC 的 per-image 部分）。"""
    im = image.resize((size, size), Image.Resampling.BILINEAR)
    x = np.asarray(im, dtype=np.float32) / 255.0
    return (x - MEAN) / STD                              # [S,S,3] float32


def prepare_inputs(image, caption, vocab, size=640, text_len=64):
    tokens = encode_caption(caption, vocab, max_text_len=text_len)
    return {
        "image": pixel_values(image, size).astype(np.float16),
        "input_ids": tokens["input_ids"].astype(np.int32),
        "attention_mask": tokens["attention_mask"].astype(np.int32),
        "token_type_ids": tokens["token_type_ids"].astype(np.int32),
        "position_ids": tokens["position_ids"].astype(np.int32),
        "text_self_attention_masks": tokens["text_self_attention_masks"].astype(np.uint8),
    }


def preprocess(imgs_dir=None, out_dir=None, caption="cat . dog .", text_len=64,
               size=640, vocab_path=None, list_prefix=""):
    """生成全部 native raw + input_list.txt + meta.json + vocab.json，返回 meta dict。"""
    imgs_dir = imgs_dir or os.path.join(ROOT, "imgs")
    out_dir = out_dir or os.path.join(ROOT, "inputs")
    vocab_path = vocab_path or os.path.join(ROOT, "bert_tokenizer", "vocab.txt")

    vocab = load_vocab(vocab_path)
    os.makedirs(out_dir, exist_ok=True)
    names = sorted(p for p in os.listdir(imgs_dir)
                   if os.path.splitext(p)[1].lower() in IMG_EXTS)
    if not names:
        raise FileNotFoundError(f"no images in {imgs_dir}")

    lines, samples = [], []
    for i, name in enumerate(names):
        path = os.path.join(imgs_dir, name)
        tag = os.path.splitext(name)[0]
        orig = Image.open(path).convert("RGB")
        arrays = prepare_inputs(orig, caption, vocab, size, text_len)
        files = []
        for n in DEV_ORDER:
            f = f"{tag}_{n}.raw"
            np.ascontiguousarray(arrays[n]).tofile(os.path.join(out_dir, f))
            files.append(f)
        prefix = list_prefix.rstrip("/")
        lines.append(" ".join(os.path.join(prefix, f) if prefix else f for f in files))
        samples.append({"index": i, "tag": tag, "caption": caption, "image": path,
                        "orig_wh": list(orig.size),
                        "token_ids": arrays["input_ids"][0].tolist(),
                        "attention": arrays["attention_mask"][0].tolist()})
        # print(f"[{i}] {name} {orig.size} ids={arrays['input_ids'][0][:12].tolist()} "
        #       f"image={arrays['image'].shape}{arrays['image'].dtype} -> {len(files)} raw",
        #       flush=True)
        print(f"[{i}] {name} {orig.size}  "
              f"image={arrays['image'].shape}{arrays['image'].dtype} -> {len(files)} raw",
              flush=True)

    with open(os.path.join(out_dir, "input_list.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    meta = {"img_size": size, "text_len": text_len, "caption": caption, "samples": samples}
    with open(os.path.join(out_dir, "meta.json"), "w") as f:
        json.dump(meta, f, indent=2)
    with open(os.path.join(out_dir, "vocab.json"), "w") as f:
        json.dump(vocab, f)
    print(f"-> {out_dir}  ({len(names)} samples)", flush=True)
    return meta


def main():
    ap = argparse.ArgumentParser(description="GroundingDINO 640 前处理（native raw）")
    ap.add_argument("--imgs", default=os.path.join(ROOT, "imgs"))
    ap.add_argument("--out", default=os.path.join(ROOT, "inputs"))
    ap.add_argument("--caption", default="cat . dog .")
    ap.add_argument("--text-len", type=int, default=64)
    ap.add_argument("--size", type=int, default=640)
    ap.add_argument("--vocab", default=os.path.join(ROOT, "bert_tokenizer", "vocab.txt"))
    ap.add_argument("--list-prefix", default="", help="input_list 里的目录前缀")
    a = ap.parse_args()
    preprocess(a.imgs, a.out, a.caption, a.text_len, a.size, a.vocab, a.list_prefix)


if __name__ == "__main__":
    main()
