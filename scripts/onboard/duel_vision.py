#!/usr/bin/env python3
"""AlohaMini 端侧前置单目轻量化视觉副进程（仅启用隔离原生总线的前置相机 forward_right）。

针对强白光与地面反光优化的双路融合追踪器：
1. 抗过曝 BGR 色差 + HSV + 轮廓形态学：
   - 橙黄剑：R-B/R-G 色差 + 面积过滤（去 MORPH_OPEN 防细剑身被抹除）
   - 紫剑：紫绿通道差 + 细长比约束（过滤纯黑围栏与微弱地面反光）
   - 美队盾：红环通道差 + 蓝芯像素 2.5× 加权（兼容红蓝盾面，无红蓝盾如纯白盾时自动回落 NONE）
2. 帧间运动威胁区兜底：背光暗紫剑挥砍时由局部运动轮廓直接输出 blade_threat
3. 硬件 320×240 MJPG @ 30fps 采集 + 单调时钟稳定 15fps UDP 推流至 127.0.0.1:5596
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import socket
import time
from pathlib import Path

import cv2
import numpy as np

DEFAULT_WIDTH = 320
DEFAULT_HEIGHT = 240
DEFAULT_FPS = 15
_KERNEL_CLOSE = np.ones((5, 5), dtype=np.uint8)
_KERNEL_MOT = np.ones((5, 5), dtype=np.uint8)


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _boxes_intersect(a: tuple[int, int, int, int], b: tuple[int, int, int, int], pad: int = 18) -> bool:
    ax1, ay1, aw, ah = a
    bx1, by1, bw, bh = b
    return not (
        ax1 + aw + pad < bx1 - pad
        or bx1 + bw + pad < ax1 - pad
        or ay1 + ah + pad < by1 - pad
        or by1 + bh + pad < ay1 - pad
    )


def _nms_xyxy(boxes: list[list[float]], scores: list[float], iou_thr: float = 0.45) -> list[int]:
    """Pure-numpy / Python greedy NMS over [x1, y1, x2, y2] boxes."""
    if not boxes:
        return []
    order = sorted(range(len(scores)), key=lambda i: scores[i], reverse=True)
    keep: list[int] = []
    while order:
        i = order.pop(0)
        keep.append(i)
        ax1, ay1, ax2, ay2 = boxes[i]
        a_area = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
        rem: list[int] = []
        for j in order:
            bx1, by1, bx2, by2 = boxes[j]
            ix1, iy1 = max(ax1, bx1), max(ay1, by1)
            ix2, iy2 = min(ax2, bx2), min(ay2, by2)
            inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
            b_area = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
            union = a_area + b_area - inter
            if union <= 0.0 or (inter / union) <= iou_thr:
                rem.append(j)
        order = rem
    return keep


class NpuDetector:
    """可插拔端侧 NPU / ONNX 推理后端（RhinoPi QCS8550 AidLite QNN 或 ONNX Runtime），失败时静默回退 color。"""

    def __init__(self, model_path: str = "", backend: str = "auto", conf_thr: float = 0.35):
        self.model_path = str(model_path or "").strip()
        self.requested_backend = str(backend or "auto").lower()
        self.conf_thr = float(conf_thr)
        self.available = False
        self.backend_name = "color"
        self.input_size = 640
        self._runner_kind = ""
        self._aid_model = None
        self._aid_interp = None
        self._ort_sess = None
        self._ort_input_name = ""
        self._ort_nhwc = False

        if self.requested_backend == "color" or not self.model_path:
            return
        if not os.path.isfile(self.model_path):
            print(f"[duel_vision] npu model not found: {self.model_path}, falling back to color", flush=True)
            return

        if not self._try_init_aidlite():
            self._try_init_onnx()

    def _try_init_aidlite(self) -> bool:
        ext = os.path.splitext(self.model_path)[1].lower()
        if ext not in (".dlc", ".bin", ".qnn", ".ctx", ".so", ".tflite"):
            return False
        try:
            import aidlite  # type: ignore
        except Exception:
            return False
        try:
            config = aidlite.Config.create_instance()
            config.implement_type = aidlite.ImplementType.TYPE_LOCAL
            if ext == ".tflite":
                config.framework_type = aidlite.FrameworkType.TYPE_TFLITE
                config.accelerate_type = aidlite.AccelerateType.TYPE_GPU
            else:
                config.framework_type = aidlite.FrameworkType.TYPE_QNN
                config.accelerate_type = aidlite.AccelerateType.TYPE_DSP
            model = aidlite.Model.create_instance(self.model_path)
            if model is None:
                return False
            interp = aidlite.InterpreterBuilder.build_interpretper_from_model_and_config(model, config)
            if interp is None or interp.init() != 0 or interp.load_model() != 0:
                return False
            in_shapes = interp.get_input_tensor_shape()
            if in_shapes and len(in_shapes[0]) >= 3:
                h_dim = int(in_shapes[0][1] if in_shapes[0][-1] in (1, 3) else in_shapes[0][2])
                if 160 <= h_dim <= 1280:
                    self.input_size = h_dim
            self._aid_model = model
            self._aid_interp = interp
            self._runner_kind = "aidlite"
            self.backend_name = "npu_qnn"
            self.available = True
            return True
        except Exception as exc:
            print(f"[duel_vision] aidlite init failed ({exc}), trying onnxruntime/color", flush=True)
            return False

    def _try_init_onnx(self) -> bool:
        if not self.model_path.lower().endswith(".onnx"):
            return False
        try:
            import onnxruntime as ort  # type: ignore
        except Exception:
            return False
        try:
            avail_eps = ort.get_available_providers()
            providers: list[str] = []
            for ep in ("QNNExecutionProvider", "CoreMLExecutionProvider", "CPUExecutionProvider"):
                if ep in avail_eps:
                    providers.append(ep)
            if not providers:
                providers = ["CPUExecutionProvider"]
            sess = ort.InferenceSession(self.model_path, providers=providers)
            inp = sess.get_inputs()[0]
            shape = inp.shape
            if len(shape) == 4:
                if isinstance(shape[-1], int) and shape[-1] == 3:
                    self._ort_nhwc = True
                    if isinstance(shape[1], int) and 160 <= shape[1] <= 1280:
                        self.input_size = int(shape[1])
                else:
                    self._ort_nhwc = False
                    if isinstance(shape[2], int) and 160 <= shape[2] <= 1280:
                        self.input_size = int(shape[2])
            self._ort_sess = sess
            self._ort_input_name = inp.name
            self._runner_kind = "ort"
            used_ep = sess.get_providers()[0] if sess.get_providers() else providers[0]
            self.backend_name = "npu_qnn" if "QNN" in used_ep else "onnx_cpu"
            self.available = True
            return True
        except Exception as exc:
            print(f"[duel_vision] onnxruntime init failed ({exc}), falling back to color", flush=True)
            return False

    def _preprocess(self, frame_bgr: np.ndarray) -> tuple[np.ndarray, float, int, int]:
        h, w = frame_bgr.shape[:2]
        sz = self.input_size
        scale = min(sz / max(1, w), sz / max(1, h))
        nw, nh = max(1, int(round(w * scale))), max(1, int(round(h * scale)))
        resized = cv2.resize(frame_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
        canvas = np.full((sz, sz, 3), 114, dtype=np.uint8)
        px, py = (sz - nw) // 2, (sz - nh) // 2
        canvas[py:py + nh, px:px + nw] = resized
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        return rgb, scale, px, py

    def _decode_yolo(self, raw: np.ndarray, scale: float, px: int, py: int, orig_w: int, orig_h: int) -> list[dict]:
        arr = np.squeeze(raw)
        if arr.ndim != 2:
            return []
        if arr.shape[0] <= 128 and arr.shape[1] > 256:
            arr = arr.T
        if arr.shape[1] < 5:
            return []
        nc = arr.shape[1] - 4
        # Auto-detect whether YOLOv5 objectness column is present (common for nc==1..80 with obj)
        boxes_cxcywh = arr[:, :4]
        cls_scores = arr[:, 4:]
        if nc >= 6 and np.max(arr[:, 4]) <= 1.0 and np.median(arr[:, 4]) < 0.25:
            # Heuristic: treat column 4 as objectness when clearly objectness-like in multi-class exports
            cls_scores = arr[:, 5:] * arr[:, 4:5]
        class_ids = np.argmax(cls_scores, axis=1)
        confs = cls_scores[np.arange(len(arr)), class_ids]
        mask = confs >= self.conf_thr
        if not np.any(mask):
            return []

        boxes_sel = boxes_cxcywh[mask]
        cids_sel = class_ids[mask]
        confs_sel = confs[mask]
        # Normalized 0..1 coordinates -> input_size scale
        if float(np.max(boxes_sel[:, :4])) <= 2.0:
            boxes_sel = boxes_sel * float(self.input_size)

        xyxy: list[list[float]] = []
        scores: list[float] = []
        cids: list[int] = []
        for (cx, cy, bw, bh), cid, cf in zip(boxes_sel, cids_sel, confs_sel):
            x1 = _clamp((float(cx) - float(bw) * 0.5 - px) / max(scale, 1e-6), 0.0, float(orig_w - 1))
            y1 = _clamp((float(cy) - float(bh) * 0.5 - py) / max(scale, 1e-6), 0.0, float(orig_h - 1))
            x2 = _clamp((float(cx) + float(bw) * 0.5 - px) / max(scale, 1e-6), 0.0, float(orig_w))
            y2 = _clamp((float(cy) + float(bh) * 0.5 - py) / max(scale, 1e-6), 0.0, float(orig_h))
            if x2 - x1 >= 4 and y2 - y1 >= 4:
                xyxy.append([x1, y1, x2, y2])
                scores.append(float(cf))
                cids.append(int(cid))

        keep = _nms_xyxy(xyxy, scores, iou_thr=0.45)
        dets: list[dict] = []
        norm_area = float(max(1, orig_w * orig_h))
        for idx in keep[:12]:
            x1, y1, x2, y2 = xyxy[idx]
            ix, iy = int(round(x1)), int(round(y1))
            iw, ih = max(1, int(round(x2 - x1))), max(1, int(round(y2 - y1)))
            cx_n = round(((ix + iw * 0.5) / orig_w) * 2.0 - 1.0, 3)
            cy_n = round(((iy + ih * 0.5) / orig_h) * 2.0 - 1.0, 3)
            dets.append({
                "cls": cids[idx],
                "conf": round(scores[idx], 3),
                "nc": nc,
                "cx": cx_n,
                "cy": cy_n,
                "area": round((iw * ih) / norm_area, 4),
                "bbox": (ix, iy, iw, ih),
            })
        return dets

    def infer(self, frame_bgr: np.ndarray) -> dict:
        out = {"ok": False, "opp_sw": None, "shield": None, "opp_roi": None, "bystander_near": False}
        if not self.available:
            return out
        orig_h, orig_w = frame_bgr.shape[:2]
        rgb, scale, px, py = self._preprocess(frame_bgr)
        raw_out = None
        try:
            if self._runner_kind == "ort" and self._ort_sess is not None:
                inp_arr = np.expand_dims(rgb if self._ort_nhwc else np.transpose(rgb, (2, 0, 1)), axis=0)
                raw_out = self._ort_sess.run(None, {self._ort_input_name: inp_arr})[0]
            elif self._runner_kind == "aidlite" and self._aid_interp is not None:
                inp_arr = np.expand_dims(rgb, axis=0).astype(np.float32)
                self._aid_interp.set_input_tensor(0, inp_arr.tobytes())
                if self._aid_interp.invoke() == 0:
                    out_shapes = self._aid_interp.get_output_tensor_shape()
                    buf = self._aid_interp.get_output_tensor(0)
                    raw_out = np.frombuffer(buf, dtype=np.float32).reshape(out_shapes[0])
        except Exception:
            return out

        if raw_out is None:
            return out
        dets = self._decode_yolo(np.asarray(raw_out), scale, px, py, orig_w, orig_h)
        if not dets:
            return out

        out["ok"] = True
        persons: list[dict] = []
        for d in dets:
            if d["nc"] <= 4:
                # Custom AlohaMini model convention: cls 0=opp_sword, cls 1=shield
                if d["cls"] == 0 and out["opp_sw"] is None:
                    out["opp_sw"] = d
                elif d["cls"] == 1 and out["shield"] is None:
                    out["shield"] = d
            elif d["cls"] == 0:
                # Standard COCO model: cls 0=person
                persons.append(d)

        if persons:
            persons.sort(key=lambda p: p["area"], reverse=True)
            out["opp_roi"] = persons[0]
            if len(persons) >= 2:
                extra_big = [p for p in persons[1:] if p["area"] >= 0.035]
                if extra_big:
                    out["bystander_near"] = True
        return out


class VisionTracker:
    """纯图像帧对手剑/盾与挥剑运动追踪器（无硬件依赖，支持离线单元测试）。"""

    def __init__(
        self,
        robot_id: str,
        width: int = DEFAULT_WIDTH,
        height: int = DEFAULT_HEIGHT,
        npu_detector: NpuDetector | None = None,
    ):
        self.robot_id = str(robot_id)
        self.width = int(width)
        self.height = int(height)
        self.is_sword_a = self.robot_id == "sword_a"
        self._npu = npu_detector
        self.backend_name = npu_detector.backend_name if (npu_detector is not None and npu_detector.available) else "color"

        self._prev_gray: np.ndarray | None = None
        self._prev_opp_cx: float | None = None
        self._prev_opp_cy: float | None = None
        self._prev_opp_at: float = -math.inf
        self._ema_vx = 0.0
        self._ema_vy = 0.0
        self._last_fps_at = time.monotonic()
        self._fps_frames = 0
        self.fps = 0.0

    def _det_from_bbox(self, area: float, bbox: tuple[int, int, int, int]) -> dict:
        x, y, w, h = bbox
        cx = round(((x + 0.5 * w) / self.width) * 2.0 - 1.0, 3)
        cy = round(((y + 0.5 * h) / self.height) * 2.0 - 1.0, 3)
        norm_area = round(area / float(self.width * self.height), 4)
        return {"ok": True, "cx": cx, "cy": cy, "area": norm_area, "bbox": (x, y, w, h)}

    def _detect_orange(self, b: np.ndarray, g: np.ndarray, r: np.ndarray, hsv: np.ndarray) -> dict:
        mask = (
            (r - b >= 18)
            & (r - g >= 12)
            & (hsv[:, :, 0] >= 4)
            & (hsv[:, :, 0] <= 28)
            & (hsv[:, :, 1] >= 95)
            & (hsv[:, :, 2] >= 95)
        ).astype(np.uint8) * 255
        mask[: int(0.24 * self.height), :] = 0
        closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _KERNEL_CLOSE)
        contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_area = 28.0
        for c in contours:
            area = float(cv2.contourArea(c))
            if area < best_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            elong = max(w, h) / max(1.0, float(min(w, h)))
            if elong >= 1.35 or area >= 90.0:
                best_area = area
                best = (x, y, w, h)
        if best is None:
            return {"ok": False, "cx": 0.0, "cy": 0.0, "area": 0.0, "bbox": None}
        return self._det_from_bbox(best_area, best)

    def _detect_purple(self, b: np.ndarray, g: np.ndarray, r: np.ndarray, hsv: np.ndarray) -> dict:
        mask = (
            (((b + r) // 2 - g) >= 12)
            & (hsv[:, :, 0] >= 112)
            & (hsv[:, :, 0] <= 170)
            & (hsv[:, :, 2] >= 35)
        ).astype(np.uint8) * 255
        mask[: int(0.20 * self.height), :] = 0
        closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _KERNEL_CLOSE)
        contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_area = 28.0
        for c in contours:
            area = float(cv2.contourArea(c))
            if area < best_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            elong = max(w, h) / max(1.0, float(min(w, h)))
            if elong >= 1.5 or area >= 95.0:
                best_area = area
                best = (x, y, w, h)
        if best is None:
            return {"ok": False, "cx": 0.0, "cy": 0.0, "area": 0.0, "bbox": None}
        return self._det_from_bbox(best_area, best)

    def _detect_shield(self, b: np.ndarray, g: np.ndarray, r: np.ndarray, hsv: np.ndarray) -> dict:
        red_mask = ((r - g >= 24) & (r - b >= 20) & (hsv[:, :, 2] >= 65)).astype(np.uint8) * 255
        red_mask[: int(0.18 * self.height), :] = 0
        red_closed = cv2.morphologyEx(red_mask, cv2.MORPH_CLOSE, _KERNEL_CLOSE)
        blue_mask = ((b - r >= 16) & (hsv[:, :, 2] >= 45)).astype(np.uint8) * 255

        contours, _ = cv2.findContours(red_closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_score = 0.0
        for c in contours:
            area = float(cv2.contourArea(c))
            if area < 120.0:
                continue
            x, y, w, h = cv2.boundingRect(c)
            ratio = w / max(1.0, float(h))
            if not (0.40 <= ratio <= 2.40):
                continue
            pad = max(6, int(0.18 * max(w, h)))
            x0, y0 = max(0, x - pad), max(0, y - pad)
            x1, y1 = min(self.width, x + w + pad), min(self.height, y + h + pad)
            blue_px = int(cv2.countNonZero(blue_mask[y0:y1, x0:x1]))
            if blue_px >= 18 or area >= 450.0:
                score = area * (2.5 if blue_px >= 18 else 0.50)
                if score > best_score:
                    best_score = score
                    best = (area, (x, y, w, h))
        if best is None:
            return {"ok": False, "cx": 0.0, "cy": 0.0, "area": 0.0, "bbox": None}
        return self._det_from_bbox(best[0], best[1])

    def _detect_motion_threat(self, gray: np.ndarray) -> dict:
        prev = self._prev_gray
        self._prev_gray = gray
        if prev is None:
            return {"ok": False, "cx": 0.0, "cy": 0.0, "area": 0.0, "bbox": None}

        y0, y1 = int(0.175 * self.height), int(0.855 * self.height)
        x0, x1 = int(0.078 * self.width), int(0.922 * self.width)
        diff = cv2.absdiff(gray[y0:y1, x0:x1], prev[y0:y1, x0:x1])
        _, m = cv2.threshold(diff, 26, 255, cv2.THRESH_BINARY)
        roi_area = float(max(1, (y1 - y0) * (x1 - x0)))
        frac = float(cv2.countNonZero(m)) / roi_area
        if not (0.004 <= frac <= 0.24):
            return {"ok": False, "cx": 0.0, "cy": 0.0, "area": 0.0, "bbox": None}

        m_closed = cv2.morphologyEx(m, cv2.MORPH_CLOSE, _KERNEL_MOT)
        contours, _ = cv2.findContours(m_closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_area = 130.0
        for c in contours:
            area = float(cv2.contourArea(c))
            if area >= best_area:
                best_area = area
                rx, ry, rw, rh = cv2.boundingRect(c)
                best = (x0 + rx, y0 + ry, rw, rh)
        if best is None:
            return {"ok": False, "cx": 0.0, "cy": 0.0, "area": 0.0, "bbox": None}
        return self._det_from_bbox(best_area, best)

    def process_bgr(self, frame_bgr: np.ndarray, now: float | None = None, *, draw_debug: bool = False) -> tuple[dict, np.ndarray | None]:
        t = time.monotonic() if now is None else float(now)
        if frame_bgr.shape[1] != self.width or frame_bgr.shape[0] != self.height:
            frame = cv2.resize(frame_bgr, (self.width, self.height), interpolation=cv2.INTER_AREA)
        else:
            frame = frame_bgr

        b = frame[:, :, 0].astype(np.int16)
        g = frame[:, :, 1].astype(np.int16)
        r = frame[:, :, 2].astype(np.int16)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (5, 5), 0)

        det_orange = self._detect_orange(b, g, r, hsv)
        det_purple = self._detect_purple(b, g, r, hsv)
        det_shield = self._detect_shield(b, g, r, hsv)
        det_motion = self._detect_motion_threat(gray)

        opp_sword = det_purple if self.is_sword_a else det_orange
        own_sword = det_orange if self.is_sword_a else det_purple

        bystander_near = False
        opp_roi = None
        if self._npu is not None and self._npu.available:
            npu_res = self._npu.infer(frame)
            bystander_near = bool(npu_res.get("bystander_near", False))
            opp_roi = npu_res.get("opp_roi")
            npu_sw = npu_res.get("opp_sw")
            if isinstance(npu_sw, dict) and npu_sw.get("bbox"):
                if not opp_sword["ok"] or npu_sw.get("area", 0.0) > opp_sword.get("area", 0.0) * 1.15:
                    opp_sword = {
                        "ok": True,
                        "cx": float(npu_sw["cx"]),
                        "cy": float(npu_sw["cy"]),
                        "area": float(npu_sw["area"]),
                        "bbox": tuple(npu_sw["bbox"]),
                    }
            npu_sh = npu_res.get("shield")
            if isinstance(npu_sh, dict) and npu_sh.get("bbox"):
                if not det_shield["ok"] or npu_sh.get("area", 0.0) > det_shield.get("area", 0.0) * 1.15:
                    det_shield = {
                        "ok": True,
                        "cx": float(npu_sh["cx"]),
                        "cy": float(npu_sh["cy"]),
                        "area": float(npu_sh["area"]),
                        "bbox": tuple(npu_sh["bbox"]),
                    }

        if opp_sword["ok"]:
            if self._prev_opp_cx is not None and self._prev_opp_cy is not None and t > self._prev_opp_at:
                dt = _clamp(t - self._prev_opp_at, 0.02, 0.50)
                inst_vx = (opp_sword["cx"] - self._prev_opp_cx) / dt
                inst_vy = (opp_sword["cy"] - self._prev_opp_cy) / dt
                self._ema_vx = 0.55 * self._ema_vx + 0.45 * inst_vx
                self._ema_vy = 0.55 * self._ema_vy + 0.45 * inst_vy
            else:
                self._ema_vx = 0.0
                self._ema_vy = 0.0
            self._prev_opp_cx = opp_sword["cx"]
            self._prev_opp_cy = opp_sword["cy"]
            self._prev_opp_at = t
        else:
            self._prev_opp_cx = None
            self._prev_opp_cy = None
            self._ema_vx *= 0.5
            self._ema_vy *= 0.5

        used_motion = False
        if opp_sword["ok"]:
            cx, cy = opp_sword["cx"], opp_sword["cy"]
            if cy < -0.18 or self._ema_vy > 0.38:
                blade_threat = "HIGH"
            elif cx < -0.18:
                blade_threat = "LEFT"
            elif cx > 0.18:
                blade_threat = "RIGHT"
            elif cy > 0.25:
                blade_threat = "LOW"
            else:
                blade_threat = "CENTER"
            sw_speed = math.hypot(self._ema_vx, self._ema_vy)
            threat_active = sw_speed >= 0.42 or (opp_sword["area"] >= 0.022 and sw_speed >= 0.20)
        elif det_motion["ok"]:
            used_motion = True
            mcx, mcy = det_motion["cx"], det_motion["cy"]
            if mcy < -0.15:
                blade_threat = "HIGH"
            elif mcx < -0.18:
                blade_threat = "LEFT"
            elif mcx > 0.18:
                blade_threat = "RIGHT"
            else:
                blade_threat = "CENTER"
            threat_active = det_motion["area"] >= 0.016
        else:
            blade_threat = "NONE"
            threat_active = False

        if not det_shield["ok"]:
            open_side = "NONE"
        else:
            scx, scy = det_shield["cx"], det_shield["cy"]
            if scx < -0.12:
                open_side = "RIGHT"
            elif scx > 0.12:
                open_side = "LEFT"
            elif scy > 0.12:
                open_side = "HIGH"
            else:
                open_side = "CENTER"

        visual_contact = False
        sw_moving = math.hypot(self._ema_vx, self._ema_vy) >= 0.18 or det_motion["area"] >= 0.010
        if own_sword["ok"] and own_sword["bbox"] is not None and own_sword["area"] >= 0.004:
            if det_shield["ok"] and det_shield["bbox"] is not None and det_shield["area"] >= 0.022:
                visual_contact = _boxes_intersect(own_sword["bbox"], det_shield["bbox"], pad=-2) and (
                    sw_moving or det_shield["area"] >= 0.055
                )
            if not visual_contact and opp_sword["ok"] and opp_sword["bbox"] is not None and opp_sword["area"] >= 0.008:
                visual_contact = _boxes_intersect(own_sword["bbox"], opp_sword["bbox"], pad=-2) and (
                    sw_moving or opp_sword["area"] >= 0.028
                )

        self._fps_frames += 1
        fps_dt = t - self._last_fps_at
        if fps_dt >= 0.5:
            self.fps = round(self._fps_frames / fps_dt, 1)
            self._fps_frames = 0
            self._last_fps_at = t

        opp_sw_eff = opp_sword if opp_sword["ok"] else (det_motion if used_motion else opp_sword)
        pkt = {
            "t": "vis",
            "rid": self.robot_id,
            "fps": self.fps,
            "backend": self.backend_name,
            "bystander_near": bystander_near,
            "opp_sw": {k: opp_sw_eff[k] for k in ("ok", "cx", "cy", "area")},
            "own_sw": {k: own_sword[k] for k in ("ok", "cx", "cy", "area")},
            "shield": {k: det_shield[k] for k in ("ok", "cx", "cy", "area")},
            "threat": blade_threat,
            "threat_active": threat_active,
            "open_side": open_side,
            "contact": visual_contact,
            "sw_vx": round(self._ema_vx, 2),
            "sw_vy": round(self._ema_vy, 2),
        }

        annotated = None
        if draw_debug:
            annotated = frame.copy()
            if isinstance(opp_roi, dict) and opp_roi.get("bbox"):
                x, y, w, h = opp_roi["bbox"]
                cv2.rectangle(annotated, (x, y), (x + w, y + h), (220, 180, 0), 1)
                cv2.putText(annotated, "OPP_ROI", (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (220, 180, 0), 1)
            if opp_sword["ok"] and opp_sword["bbox"]:
                x, y, w, h = opp_sword["bbox"]
                cv2.rectangle(annotated, (x, y), (x + w, y + h), (255, 0, 255), 2)
                cv2.putText(annotated, "OPP_SW", (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 255), 1)
            if own_sword["ok"] and own_sword["bbox"]:
                x, y, w, h = own_sword["bbox"]
                cv2.rectangle(annotated, (x, y), (x + w, y + h), (0, 200, 255), 2)
                cv2.putText(annotated, "OWN_SW", (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 200, 255), 1)
            if det_shield["ok"] and det_shield["bbox"]:
                x, y, w, h = det_shield["bbox"]
                cv2.rectangle(annotated, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.putText(annotated, "SHIELD", (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
            if used_motion and det_motion["bbox"]:
                x, y, w, h = det_motion["bbox"]
                cv2.rectangle(annotated, (x, y), (x + w, y + h), (255, 255, 0), 2)
                cv2.putText(annotated, "MOTION", (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 0), 1)
            b_tag = self.backend_name.upper()
            warn_tag = " CROWD!" if bystander_near else ""
            hud = f"[{b_tag}] thr={blade_threat}{'*' if threat_active else ''} open={open_side} {self.fps:.0f}fps{warn_tag}"
            cv2.putText(annotated, hud, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (255, 255, 255), 1)

        return pkt, annotated


def _apply_flip(frame: np.ndarray, mode: str) -> np.ndarray:
    if mode == "180":
        return cv2.rotate(frame, cv2.ROTATE_180)
    if mode == "h":
        return cv2.flip(frame, 1)
    if mode == "v":
        return cv2.flip(frame, 0)
    return frame


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="AlohaMini front monocular vision sidecar")
    parser.add_argument("--robot-id", default=os.environ.get("ROBOT_ID", "sword_a"))
    parser.add_argument("--device", default="/dev/am_camera_forward_right")
    parser.add_argument("--udp-host", default="127.0.0.1")
    parser.add_argument("--udp-port", type=int, default=5596)
    parser.add_argument("--width", type=int, default=DEFAULT_WIDTH)
    parser.add_argument("--height", type=int, default=DEFAULT_HEIGHT)
    parser.add_argument("--fps", type=int, default=DEFAULT_FPS)
    parser.add_argument("--flip", choices=("0", "180", "h", "v"), default="0")
    parser.add_argument("--snapshot", default="/tmp/duel_vision_debug.jpg")
    parser.add_argument("--panel-ppm", default="/tmp/duel_vision_panel.ppm")
    parser.add_argument("--panel-fps", type=float, default=5.0)
    parser.add_argument("--panel-size", default="200x150")
    parser.add_argument("--backend", choices=("auto", "color", "npu"), default=os.environ.get("VISION_BACKEND", "auto"))
    parser.add_argument("--npu-model", default=os.environ.get("VISION_NPU_MODEL", ""))
    args = parser.parse_args(argv)

    stop_flag = {"stop": False}

    def _on_sig(*_):
        stop_flag["stop"] = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    npu_det = NpuDetector(model_path=args.npu_model, backend=args.backend) if args.backend != "color" else None
    tracker = VisionTracker(args.robot_id, width=args.width, height=args.height, npu_detector=npu_det)
    print(f"[duel_vision] robot={args.robot_id} backend={tracker.backend_name} dev={args.device}", flush=True)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (args.udp_host, int(args.udp_port))
    snap_path = Path(args.snapshot) if args.snapshot else None
    panel_path = Path(args.panel_ppm) if args.panel_ppm else None
    try:
        pw_s, ph_s = str(args.panel_size).lower().split("x", 1)
        panel_wh = (max(64, int(pw_s)), max(48, int(ph_s)))
    except Exception:
        panel_wh = (200, 150)
    panel_period = 1.0 / max(1.0, float(args.panel_fps))
    raw_path = Path("/tmp/duel_vision_raw.jpg")

    cap = None
    last_snap = -math.inf
    last_panel = -math.inf
    raw_saved = False
    period = 1.0 / max(1, int(args.fps))
    next_t = time.monotonic()

    try:
        while not stop_flag["stop"]:
            if cap is None or not cap.isOpened():
                dev_arg = int(args.device) if args.device.isdigit() else args.device
                cap = cv2.VideoCapture(dev_arg, cv2.CAP_V4L2)
                if not cap.isOpened():
                    time.sleep(2.0)
                    continue
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
                # 硬件侧采 30fps 消除帧间隔等待，循环内再按目标帧率单调节拍推流
                cap.set(cv2.CAP_PROP_FPS, 30)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                next_t = time.monotonic()

            ok, frame = cap.read()
            if not ok or frame is None:
                cap.release()
                cap = None
                time.sleep(2.0)
                continue

            now = time.monotonic()
            if now < next_t:
                time.sleep(next_t - now)
                now = time.monotonic()
            next_t = max(now, next_t + period)

            frame = _apply_flip(frame, args.flip)
            need_snap = snap_path is not None and (now - last_snap >= 2.5)
            need_panel = panel_path is not None and (now - last_panel >= panel_period)
            pkt, dbg = tracker.process_bgr(frame, now=now, draw_debug=(need_snap or need_panel))

            try:
                sock.sendto(json.dumps(pkt, separators=(",", ":")).encode("utf-8"), target)
            except OSError:
                pass

            if not raw_saved:
                try:
                    cv2.imwrite(str(raw_path), frame)
                    raw_saved = True
                except Exception:
                    pass
            if need_panel and dbg is not None and panel_path is not None:
                try:
                    small = cv2.resize(dbg, panel_wh, interpolation=cv2.INTER_AREA)
                    tmp_ppm = panel_path.with_name(f".{panel_path.stem}.tmp.ppm")
                    cv2.imwrite(str(tmp_ppm), small)
                    os.replace(tmp_ppm, panel_path)
                    last_panel = now
                except Exception:
                    pass
            if need_snap and dbg is not None and snap_path is not None:
                try:
                    tmp_snap = snap_path.with_suffix(".tmp.jpg")
                    cv2.imwrite(str(tmp_snap), dbg)
                    os.replace(tmp_snap, snap_path)
                    last_snap = now
                except Exception:
                    pass
    finally:
        if cap is not None:
            cap.release()
        sock.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
