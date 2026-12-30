#!/usr/bin/env python3
"""后处理：读 qnn-net-run 的 pred_boxes / pred_logits，解码、画框、出结果（纯 Python）。

后处理：
  1. pred_logits [900,256] 取前 text_len=64 列（对应 caption token），sigmoid → 分数；
     padding 位置（attention=0）置 −1。
  2. 每个 query 取最大 token 分数作为该框分数，阈值 0.35。
  3. 框是相对 640×640 方形画布归一化的 cxcywh → 乘原图 W/H 得像素 xyxy
     （预处理是直接 resize，不保比例）。
  4. token 分数 ≥0.5 且非特殊/#/## 的词拼成短语作为标签。

依赖：python3 + numpy + Pillow（板端可直接跑）。
"""
import json
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont

TEXT_THR = 0.5
FONTS = ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
         "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")


def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x, -60, 60)))


def font(size=18):
    for p in FONTS:
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def phrase_of(ids_row, word_scores, vocab):
    words = []
    for tid, score in zip(ids_row, word_scores):
        if score < TEXT_THR:
            continue
        w = vocab.get(int(tid), "")
        if not w or w.startswith("[") or w.startswith("##"):
            continue
        words.append(w)
    return " ".join(words)


def decode_detections(boxes, logits, ids, attention, vocab, image_size, box_thr=0.35):
    w, h = image_size
    scores = np.where(attention[None, :] > 0, sigmoid(logits[:, :len(ids)]), -1.0)
    best = scores.max(axis=1)
    detections = []
    for i in np.nonzero(best >= box_thr)[0]:
        cx, cy, bw, bh = box = [min(max(float(v), 0.0), 1.0) for v in boxes[i]]
        x0, y0 = (cx - bw / 2) * w, (cy - bh / 2) * h
        x1, y1 = (cx + bw / 2) * w, (cy + bh / 2) * h
        detections.append({
            "phrase": phrase_of(ids, scores[i], vocab) or "object",
            "score": round(float(best[i]), 4),
            "box_xyxy_px": [round(v, 1) for v in (x0, y0, x1, y1)],
            "box_cxcywh_norm": [round(v, 4) for v in box],
        })
    detections.sort(key=lambda detection: -detection["score"])
    return detections, float(best.max())


def parse_netrun_ms(prof_dir):
    """从 qnn-profile-viewer 的输出里取 Execute Stats (Average) -> NetRun（ms）。"""
    if not os.path.isdir(prof_dir):
        return None
    for name in sorted(os.listdir(prof_dir)):
        if not name.startswith("profile_"):
            continue
        txt = open(os.path.join(prof_dir, name), errors="ignore").read()
        if "Execute Stats" not in txt:
            continue
        in_avg = False
        for line in txt.splitlines():
            if "Execute Stats (Average)" in line:
                in_avg = True
                continue
            if in_avg and line.strip().startswith("NetRun:"):
                us = float(line.split(":", 1)[1].split()[0])     # "NetRun: 592246 us"
                return us / 1000.0
    return None


def render(inputs_dir, outputs_dir, vis_dir, results_path, ms=None, wall=None,
           box_thr=0.35, graph="groundingdino_qcs8550", device_label="IQ8 (QCS8275)"):
    """解码 device 输出、画框、写 results.json；返回逐图条目。"""
    meta = json.load(open(os.path.join(inputs_dir, "meta.json")))
    inv = {int(v): k for k, v in
           json.load(open(os.path.join(inputs_dir, "vocab.json"))).items()}
    os.makedirs(vis_dir, exist_ok=True)
    fnt = font(18)
    LEN = meta["text_len"]
    entries = []

    for s in meta["samples"]:
        d = os.path.join(outputs_dir, f"Result_{s['index']}")
        boxes = np.fromfile(os.path.join(d, "pred_boxes.raw"),
                            dtype=np.float32).reshape(900, 4)
        logits = np.fromfile(os.path.join(d, "pred_logits.raw"),
                             dtype=np.float32).reshape(900, 256)
        ids = np.asarray(s["token_ids"])
        att = np.asarray(s["attention"])
        src = s["image"]
        if not os.path.exists(src):
            src = os.path.join(os.path.dirname(inputs_dir), "imgs", os.path.basename(src))
        image = Image.open(src).convert("RGB")
        w, h = image.size
        draw = ImageDraw.Draw(image)

        dets, best_score = decode_detections(boxes, logits, ids, att, inv, image.size, box_thr)
        for detection in dets:
            x0, y0, x1, y1 = detection["box_xyxy_px"]
            draw.rectangle([x0, y0, x1, y1], outline=(0, 220, 0), width=3)
            label = f"{detection['phrase']} {detection['score']:.2f}"
            tb = draw.textbbox((x0, y0), label, font=fnt)
            draw.rectangle(tb, fill=(0, 220, 0))
            draw.text((x0, y0), label, fill="black", font=fnt)

        footer = (f"prompt: {meta['caption']}   dets>={box_thr}: {len(dets)}   "
                  + (f"{device_label} qnn-net-run mean {ms:.1f} ms/frame" if ms
                     else f"{device_label} qnn-net-run"))
        tw = int(ImageDraw.Draw(image).textlength(footer, font=fnt)) + 16
        canvas = Image.new("RGB", (max(w, tw), h + 28), (0, 0, 0))
        canvas.paste(image, (0, 0))
        ImageDraw.Draw(canvas).text((8, h + 6), footer, fill=(255, 255, 255), font=fnt)
        out = os.path.join(vis_dir, f"{s['tag']}.jpg")
        canvas.save(out, quality=92)
        entries.append({"tag": s["tag"], "image": s["image"], "caption": meta["caption"],
                        "output": out, "detections": dets})
        # print(f"{s['tag']}: {len(dets)} dets  max_score={best.max():.3f} -> {out}", flush=True)
        print(f"{s['tag']}: {len(dets)} dets  max_score={best_score:.3f} ", flush=True)

    json.dump({"graph": graph, "device": device_label, "text_len": LEN,
               "box_threshold": box_thr, "caption": meta["caption"],
               "graph_ms_average": ms, "wall_seconds": wall, "images": entries},
              open(results_path, "w"), indent=2)
    print(f"-> {results_path}", flush=True)
    return entries
