"""
MK-06 Phase 5: Real OpenCV Image-Based Computer Vision Perception.
Processes rendered head-camera RGB frames via OpenCV HSV segmentation, morphological
filtering, contour bounding boxes, nearest-centroid tracking, and pinhole depth estimation.
Never fabricates confidence scores; clearly distinguishes CV inference from ground-truth metadata.
"""

from __future__ import annotations

import base64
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

    def _assign_tracks(self, detections: List[Dict[str, Any]]) -> None:
        # Match the closest pairs first so contour order cannot steal a nearer match.
        centers = []
        candidates = []
        for index, obj in enumerate(detections):
            x, y, w, h = obj["bboxPx"]
            cx, cy = x + w * 0.5, y + h * 0.5
            centers.append((cx, cy))
            for tid, label, px, py in self._prev_tracks:
                if label == obj["label"]:
                    distance = float(np.hypot(cx - px, cy - py))
                    if distance < 42.0:
                        candidates.append((distance, index, tid))

        used = set()
        for _, index, tid in sorted(candidates):
            if tid not in used and "trackId" not in detections[index]:
                detections[index]["trackId"] = tid
                used.add(tid)

        self._prev_tracks = []
        for obj, (cx, cy) in zip(detections, centers):
            if "trackId" not in obj:
                obj["trackId"] = self._next_track_id
                self._next_track_id += 1
            self._prev_tracks.append((obj["trackId"], obj["label"], cx, cy))

    def detect_from_bgr(self, bgr: np.ndarray, fov_deg: float = 72.0) -> Dict[str, Any]:
        h, w = bgr.shape[:2]
        fy = (h * 0.5) / max(1e-4, np.tan(np.deg2rad(fov_deg * 0.5)))
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        kernel = np.ones((3, 3), np.uint8)

        detections: List[Dict[str, Any]] = []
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
                est_depth_m = round(float((fy * nom_h) / max(4, bh)), 3)
                uncertainty_m = round(float(max(0.02, est_depth_m * 0.08)), 3)
                detections.append(
                    {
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

        detections.sort(key=lambda d: d["areaPx"], reverse=True)
        detections = detections[:12]
        self._assign_tracks(detections)
        return {
            "source": "opencv_image_inference",
            "frameWidth": int(w),
            "frameHeight": int(h),
            "calibration": {"fx": round(float(fy), 2), "fy": round(float(fy), 2), "cx": w * 0.5, "cy": h * 0.5},
            "detections": detections,
        }

    def detect_from_base64(self, image_b64: str, fov_deg: float = 72.0) -> Dict[str, Any]:
        payload = image_b64.split(",", 1)[1] if "," in image_b64 else image_b64
        raw = base64.b64decode(payload)
        arr = np.frombuffer(raw, dtype=np.uint8)
        bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if bgr is None:
            return {"source": "opencv_image_inference", "error": "Invalid image buffer", "detections": []}
        return self.detect_from_bgr(bgr, fov_deg=fov_deg)
