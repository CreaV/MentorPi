"""Pluggable person detector backends + lightweight torso HSV appearance descriptor.

Supported backends:
  - 'onnx_yolo': Ultralytics YOLOv8n / YOLO11n exported to ONNX (output shape
                 [1, 84, N] or [1, N, 84], COCO class 0 = person). Runs via
                 onnxruntime if installed, otherwise falls back to cv2.dnn.
                 Recommended on Pi 5: YOLO11n @ 320x320 (~15-25 FPS CPU).
  - 'hog':       OpenCV built-in HOG people detector (zero external model
                 weights; useful for smoke-testing the pipeline immediately).
  - 'auto':      Uses 'onnx_yolo' when a valid model_path is found, else 'hog'.
"""
from __future__ import annotations

import os
from typing import Optional
import numpy as np

from .types import Detection2D


def extract_torso_hsv_hist(
    bgr_image: np.ndarray,
    x_min: float,
    y_min: float,
    x_max: float,
    y_max: float,
    bins: int = 16,
) -> Optional[np.ndarray]:
    """Compute a compact L1-normalized Hue+Saturation histogram from the central torso."""
    import cv2

    h_img, w_img = bgr_image.shape[:2]
    bw = max(1.0, x_max - x_min)
    bh = max(1.0, y_max - y_min)

    # Central torso patch: x in [25%, 75%], y in [20%, 60%] -> avoids background & legs
    x0 = max(0, min(w_img - 1, int(x_min + 0.25 * bw)))
    x1 = max(x0 + 1, min(w_img, int(x_min + 0.75 * bw)))
    y0 = max(0, min(h_img - 1, int(y_min + 0.20 * bh)))
    y1 = max(y0 + 1, min(h_img, int(y_min + 0.60 * bh)))
    patch = bgr_image[y0:y1, x0:x1]
    if patch.size == 0:
        return None

    hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
    # 12 hue bins (colored clothing) + 4 value bins (handles black/white/gray clothing!)
    h_bins = max(4, bins - 4)
    v_bins = bins - h_bins

    sat_mask = (hsv[:, :, 1] >= 40) & (hsv[:, :, 2] >= 35)
    h_vals = hsv[:, :, 0][sat_mask]
    v_vals = hsv[:, :, 2]

    h_hist, _ = np.histogram(h_vals, bins=h_bins, range=(0, 180))
    v_hist, _ = np.histogram(v_vals, bins=v_bins, range=(0, 256))

    # Weight chromatic hue stronger when saturated pixels exist, keep luminance for monochrome clothes
    h_hist = h_hist.astype(np.float32)
    v_hist = v_hist.astype(np.float32)
    if h_hist.sum() > 0:
        h_hist /= h_hist.sum()
    if v_hist.sum() > 0:
        v_hist /= v_hist.sum()
    desc = np.concatenate([0.70 * h_hist, 0.30 * v_hist])
    total = float(desc.sum())
    if total <= 1e-9:
        return None
    return (desc / total).astype(np.float32)


def _nms_xyxy(boxes: np.ndarray, scores: np.ndarray, iou_thr: float) -> list[int]:
    if len(boxes) == 0:
        return []
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()[::-1]
    keep: list[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        iou = inter / np.maximum(1e-6, areas[i] + areas[order[1:]] - inter)
        order = order[1:][iou <= iou_thr]
    return keep


class BasePersonDetector:
    name: str = 'base'

    def detect(self, bgr_image: np.ndarray) -> list[Detection2D]:
        raise NotImplementedError


class OnnxYoloPersonDetector(BasePersonDetector):
    """YOLOv8n / YOLO11n ONNX person detector (COCO class 0)."""

    name = 'onnx_yolo'

    def __init__(
        self,
        model_path: str,
        *,
        input_size: int = 320,
        conf_threshold: float = 0.42,
        iou_threshold: float = 0.45,
        num_threads: int = 2,
    ):
        self.model_path = model_path
        self.input_size = int(input_size)
        self.conf_threshold = float(conf_threshold)
        self.iou_threshold = float(iou_threshold)
        self._ort_session = None
        self._ort_input_name = None
        self._cv_net = None

        try:
            import onnxruntime as ort
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = max(1, int(num_threads))
            opts.inter_op_num_threads = 1
            self._ort_session = ort.InferenceSession(
                model_path, sess_options=opts, providers=['CPUExecutionProvider']
            )
            self._ort_input_name = self._ort_session.get_inputs()[0].name
            self.name = 'onnx_yolo(ort)'
        except Exception:
            import cv2
            self._cv_net = cv2.dnn.readNetFromONNX(model_path)
            self.name = 'onnx_yolo(cv2.dnn)'

    def detect(self, bgr_image: np.ndarray) -> list[Detection2D]:
        import cv2

        h, w = bgr_image.shape[:2]
        sz = self.input_size

        # Letterbox resize preserving aspect ratio
        scale = min(sz / w, sz / h)
        nw, nh = int(round(w * scale)), int(round(h * scale))
        resized = cv2.resize(bgr_image, (nw, nh), interpolation=cv2.INTER_LINEAR)
        canvas = np.full((sz, sz, 3), 114, dtype=np.uint8)
        pad_x = (sz - nw) // 2
        pad_y = (sz - nh) // 2
        canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = resized

        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        blob = (rgb.astype(np.float32) / 255.0).transpose(2, 0, 1)[None, ...]

        if self._ort_session is not None:
            raw = self._ort_session.run(None, {self._ort_input_name: blob})[0]
        else:
            self._cv_net.setInput(blob)
            raw = self._cv_net.forward()

        out = np.squeeze(raw, axis=0)
        # Ultralytics YOLOv8/11 ONNX default: (4+nc, N) -> transpose to (N, 4+nc)
        if out.ndim == 2 and out.shape[0] < out.shape[1] and out.shape[0] <= 128:
            out = out.T
        if out.ndim != 2 or out.shape[1] < 5:
            return []

        # COCO class 0 (person) confidence is column 4 (v8/v11 has no separate obj score)
        person_scores = out[:, 4]
        mask = person_scores >= self.conf_threshold
        if not np.any(mask):
            return []

        sel = out[mask]
        scores = person_scores[mask]
        cx, cy, bw, bh = sel[:, 0], sel[:, 1], sel[:, 2], sel[:, 3]
        x1 = np.clip((cx - 0.5 * bw - pad_x) / scale, 0.0, float(w))
        y1 = np.clip((cy - 0.5 * bh - pad_y) / scale, 0.0, float(h))
        x2 = np.clip((cx + 0.5 * bw - pad_x) / scale, 0.0, float(w))
        y2 = np.clip((cy + 0.5 * bh - pad_y) / scale, 0.0, float(h))
        boxes = np.stack([x1, y1, x2, y2], axis=1)

        keep = _nms_xyxy(boxes, scores, self.iou_threshold)
        results: list[Detection2D] = []
        for idx in keep:
            bx1, by1, bx2, by2 = boxes[idx]
            if (bx2 - bx1) < 16.0 or (by2 - by1) < 32.0:
                continue
            app = extract_torso_hsv_hist(bgr_image, bx1, by1, bx2, by2)
            results.append(Detection2D(
                x_min=float(bx1), y_min=float(by1),
                x_max=float(bx2), y_max=float(by2),
                score=float(scores[idx]),
                img_w=w, img_h=h,
                appearance=app,
            ))
        return results


class HogPersonDetector(BasePersonDetector):
    """Zero-weight OpenCV HOG fallback for bench bringup when no ONNX model is present."""

    name = 'hog'

    def __init__(self, *, conf_threshold: float = 0.25):
        import cv2
        self.conf_threshold = float(conf_threshold)
        self._hog = cv2.HOGDescriptor()
        self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())

    def detect(self, bgr_image: np.ndarray) -> list[Detection2D]:
        h, w = bgr_image.shape[:2]
        rects, weights = self._hog.detectMultiScale(
            bgr_image, winStride=(8, 8), padding=(4, 4), scale=1.08
        )
        results: list[Detection2D] = []
        if len(rects) == 0:
            return results
        boxes = []
        scores = []
        for (x, y, bw, bh), weight in zip(rects, weights):
            score = float(weight)
            if score < self.conf_threshold:
                continue
            boxes.append([float(x), float(y), float(x + bw), float(y + bh)])
            scores.append(min(1.0, score))
        if not boxes:
            return results
        boxes_arr = np.array(boxes, dtype=np.float32)
        scores_arr = np.array(scores, dtype=np.float32)
        for idx in _nms_xyxy(boxes_arr, scores_arr, 0.45):
            bx1, by1, bx2, by2 = boxes_arr[idx]
            app = extract_torso_hsv_hist(bgr_image, bx1, by1, bx2, by2)
            results.append(Detection2D(
                x_min=float(bx1), y_min=float(by1),
                x_max=float(bx2), y_max=float(by2),
                score=float(scores_arr[idx]),
                img_w=w, img_h=h,
                appearance=app,
            ))
        return results


def build_detector(
    backend: str = 'auto',
    model_path: str = '',
    *,
    input_size: int = 320,
    conf_threshold: float = 0.42,
    num_threads: int = 2,
) -> BasePersonDetector:
    """Instantiate requested detector backend with safe fallback."""
    resolved = os.path.expanduser(model_path.strip()) if model_path else ''
    if not resolved:
        for candidate in (
            os.path.expanduser('~/models/yolo11n.onnx'),
            os.path.expanduser('~/models/yolov8n.onnx'),
        ):
            if os.path.isfile(candidate):
                resolved = candidate
                break

    if backend == 'onnx_yolo' or (backend == 'auto' and resolved and os.path.isfile(resolved)):
        if not resolved or not os.path.isfile(resolved):
            raise FileNotFoundError(
                f'onnx_yolo requested but model_path not found: "{resolved}"'
            )
        return OnnxYoloPersonDetector(
            resolved,
            input_size=input_size,
            conf_threshold=conf_threshold,
            num_threads=num_threads,
        )
    return HogPersonDetector(conf_threshold=min(0.25, conf_threshold))
