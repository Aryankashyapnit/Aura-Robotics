"""
MK-06 Phase 5: Real OpenCV Image-Based Computer Vision Perception.
Processes rendered head-camera RGB frames via OpenCV HSV segmentation, morphological
filtering, contour bounding boxes, nearest-centroid tracking, and pinhole depth estimation.
Never fabricates confidence scores; clearly distinguishes CV inference from ground-truth metadata.
"""

from __future__ import annotations

import base64
import binascii
from typing import Any, Dict, List, Tuple

import cv2
import numpy as np


# Calibrated pinhole intrinsics for 480x300 head camera at 72 deg vertical FOV
DEFAULT_CALIBRATION = {
    "width": 480,
    "height": 300,
    "fov_deg": 72.0,
    "fx": 206.5,
    "fy": 206.5,
    "cx": 240.0,
    "cy": 150.0,
}

COLOR_PROFILES: List[Tuple[str, np.ndarray, np.ndarray, float]] = [
    # (label, hsv_low, hsv_high, nominal_height_m)
    ("Red Cube", np.array([0, 110, 80]), np.array([10, 255, 255]), 0.09),
    ("Red Cube", np.array([168, 110, 80]), np.array([180, 255, 255]), 0.09),
    ("Amber Block", np.array([15, 110, 90]), np.array([32, 255, 255]), 0.085),
    ("Green Sphere", np.array([38, 80, 70]), np.array([82, 255, 255]), 0.09),
]


class OpenCvPerceptionPipeline:
    def __init__(self) -> None:
        self._next_track_id = 1
        self._prev_tracks: List[Tuple[int, str, float, float]] = []

    def _assign_track_id(self, label: str, cx: float, cy: float) -> int:
        best_id = None
        best_dist = 42.0
        for tid, tlabel, px, py in self._prev_tracks:
            if tlabel != label:
                continue
            d = float(np.hypot(cx - px, cy - py))
            if d < best_dist:
                best_dist = d
                best_id = tid
        if best_id is None:
            best_id = self._next_track_id
            self._next_track_id += 1
        return best_id

    def detect_from_bgr(self, bgr: np.ndarray, fov_deg: float = 72.0) -> Dict[str, Any]:
        h, w = bgr.shape[:2]
        fy = (h * 0.5) / max(1e-4, np.tan(np.deg2rad(fov_deg * 0.5)))
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        kernel = np.ones((3, 3), np.uint8)

        detections: List[Dict[str, Any]] = []
        new_tracks: List[Tuple[int, str, float, float]] = []
        grouped_masks: Dict[str, Tuple[np.ndarray, float]] = {}

        for label, low, high, nom_h in COLOR_PROFILES:
            mask = cv2.inRange(hsv, low, high)
            if label in grouped_masks:
                prev_m, _ = grouped_masks[label]
                grouped_masks[label] = (cv2.bitwise_or(prev_m, mask), nom_h)
            else:
                grouped_masks[label] = (mask, nom_h)

        for label, (raw_mask, nom_h) in grouped_masks.items():
            clean = cv2.morphologyEx(raw_mask, cv2.MORPH_OPEN, kernel)
            clean = cv2.morphologyEx(clean, cv2.MORPH_CLOSE, kernel)
            contours, _ = cv2.findContours(clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = float(cv2.contourArea(cnt))
                if area < 45.0:
                    continue
                x, y, bw, bh = cv2.boundingRect(cnt)
                solidity = area / max(1.0, float(bw * bh))
                # Heuristic geometric segmentation score (NOT calibrated neural-network confidence)
                seg_score = round(float(min(0.99, max(0.15, solidity * min(1.0, area / 450.0)))), 3)
                cx_px = x + bw * 0.5
                cy_px = y + bh * 0.5
                tid = self._assign_track_id(label, cx_px, cy_px)
                new_tracks.append((tid, label, cx_px, cy_px))

                est_depth_m = round(float((fy * nom_h) / max(4, bh)), 3)
                uncertainty_m = round(float(max(0.02, est_depth_m * 0.08)), 3)
                detections.append(
                    {
                        "trackId": tid,
                        "label": label,
                        "source": "opencv_image_inference",
                        "depthSource": "estimated_depth_pinhole",
                        "bboxPx": [int(x), int(y), int(bw), int(bh)],
                        "areaPx": int(area),
                        "heuristicScore": seg_score,
                        "confidence": seg_score,
                        "estimatedDepthMeters": est_depth_m,
                        "uncertaintyMeters": uncertainty_m,
                    }
                )

        self._prev_tracks = new_tracks
        detections.sort(key=lambda d: d["areaPx"], reverse=True)
        return {
            "source": "opencv_image_inference",
            "frameWidth": int(w),
            "frameHeight": int(h),
            "calibration": {"fx": round(float(fy), 2), "fy": round(float(fy), 2), "cx": w * 0.5, "cy": h * 0.5},
            "detections": detections[:12],
        }

    def detect_from_base64(self, image_b64: str, fov_deg: float = 72.0) -> Dict[str, Any]:
        payload = image_b64.split(",", 1)[1] if "," in image_b64 else image_b64
        try:
            raw = base64.b64decode(payload)
        except (binascii.Error, ValueError):
            raw = b""
        # imdecode raises on an empty buffer instead of returning None.
        bgr = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR) if raw else None
        if bgr is None:
            return {"source": "opencv_image_inference", "error": "Invalid image buffer", "detections": []}
        return self.detect_from_bgr(bgr, fov_deg=fov_deg)
