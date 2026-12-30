"""GroundingDINO and SAM ViT-B with three resident IQ8 HTP contexts."""

from datetime import datetime
from importlib.util import module_from_spec, spec_from_file_location
import os
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw

from _openclaw_qnn import Model


def _load_script(directory, model, script):
    spec = spec_from_file_location(f"iq8_{model}_{script}", directory / "scripts" / f"{script}.py")
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class QnnSegmentation:
    def __init__(self):
        root = Path("third_party/iq8_qnn").resolve()
        dino = root / "gd640_aimo_run"
        sam = root / "sam_vit_b_640_device"
        self._dino_pre = _load_script(dino, "dino", "preprocess")
        self._dino_post = _load_script(dino, "dino", "postprocess")
        self._sam_pre = _load_script(sam, "sam", "preprocess")
        self._sam_post = _load_script(sam, "sam", "postprocess")
        self._vocab = self._dino_pre.load_vocab(dino / "bert_tokenizer" / "vocab.txt")
        self._words = {token_id: word for word, token_id in self._vocab.items()}
        self._debug_dir = Path("/tmp/grab_debug")
        self._debug_dir.mkdir(exist_ok=True)

        # Match the burst profile used by the project's qnn-net-run pipeline.
        os.environ["QNN_HTP_BURST"] = "1"
        self._dino = Model(str(dino / "ctx" / "groundingdino_qcs8550_fp16.qnn248.ctx.bin"))
        self._encoder = Model(str(sam / "ctx" / "sam_vit_b_encoder_640.bin"))
        self._decoder = Model(str(sam / "ctx" / "sam_vit_b_decoder_640.bin"))

    def segment_target(self, image, target_name, confidence_threshold):
        """Return the camera-resolution mask, score, selected box and debug images."""
        rgb = Image.fromarray(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
        stamp = datetime.now().strftime("%H%M%S_%f")
        dino_image = self._debug_dir / f"dino_{stamp}.jpg"
        sam_image = self._debug_dir / f"sam_{stamp}.jpg"

        caption = f"{target_name.rstrip('.').strip()} ."
        inputs = self._dino_pre.prepare_inputs(rgb, caption, self._vocab)
        packed = b"".join(inputs[name].tobytes() for name in self._dino_pre.DEV_ORDER)
        outputs = self._dino.execute(packed)
        boxes = np.frombuffer(outputs["pred_boxes"], np.float16).astype(np.float32).reshape(900, 4)
        logits = np.frombuffer(outputs["pred_logits"], np.float16).astype(np.float32).reshape(900, 256)
        detections, _ = self._dino_post.decode_detections(
            boxes, logits, inputs["input_ids"][0], inputs["attention_mask"][0],
            self._words, rgb.size,
        )
        picture = rgb.copy()
        draw = ImageDraw.Draw(picture)
        for detection in detections:
            x, y, _, _ = detection["box_xyxy_px"]
            draw.rectangle(detection["box_xyxy_px"], outline=(0, 220, 0), width=3)
            draw.text((x, y), f"{detection['phrase']} {detection['score']:.2f}", fill="white")
        picture.save(dino_image, quality=92)

        if not detections:
            raise RuntimeError(f"GroundingDINO 未检测到 {target_name}，检测图 {dino_image}")
        detection = detections[0]
        confidence = detection["score"]
        if confidence < confidence_threshold:
            raise RuntimeError(
                f"目标置信度过低：{confidence:.2f} < {confidence_threshold:.2f}，检测图 {dino_image}"
            )
        if detection["phrase"] == "object" and target_name.lower() != "object":
            raise RuntimeError(f"检测框未匹配目标名称 {target_name}，检测图 {dino_image}")
        w, h = rgb.size
        box = np.clip(detection["box_xyxy_px"], 0.0, [w, h, w, h])
        if not np.isfinite(box).all() or box[0] >= box[2] or box[1] >= box[3]:
            raise RuntimeError(f"目标检测框无效：{box.tolist()}")

        pixels, box_640, resized, scale = self._sam_pre.prepare_inputs(rgb, box)
        # UFIXED_POINT_16 scale/offset from sam_vit_b_encoder_640.bin.
        quantized = np.clip(np.rint(pixels / np.float32(7.26009603e-05)) + 29172, 0, 65535)
        encoded = self._encoder.execute(quantized.astype(np.uint16).tobytes())
        native = np.frombuffer(encoded["image_embeddings"], np.uint16)
        embeddings = (native.astype(np.float32) - 34168) * np.float32(2.76172595e-05)
        decoded = self._decoder.execute(
            embeddings.astype(np.float16).tobytes() + np.asarray(box_640, np.float16).tobytes()
        )
        logits = np.frombuffer(decoded["low_res_masks"], np.float16).astype(np.float32)
        mask = self._sam_post.restore_logits(logits, 640, resized, rgb.size) > 0

        overlay = np.asarray(rgb).copy()
        overlay[mask] = 0.5 * overlay[mask] + [127.5, 0, 0]
        picture = Image.fromarray(overlay)
        ImageDraw.Draw(picture).rectangle([v / scale for v in box_640], outline=(255, 255, 0), width=3)
        picture.save(sam_image, quality=92)
        return mask, confidence, box, dino_image, sam_image
