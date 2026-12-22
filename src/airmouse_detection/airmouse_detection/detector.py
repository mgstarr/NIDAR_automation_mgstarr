"""Survivor detector core (no ROS imports): the detection team's model behind a small class.

This follows the usage in external/NIDAR-Automation/README.md section 7 ("Using the detector
today (v0)") and its detection-output spec v0.1 (cv/detectors/detect_survivors.py):

    det = SurvivorDetector(weights, conf=0.403, imgsz=416, device='cpu')
    detections = det.detect(frame_bgr)          # list of dicts, spec v0.1 fields:
        {"det_id": 0, "class_name": "person", "confidence": 0.87,
         "bbox_xyxy": [x1, y1, x2, y2], "bbox_center": [cx, cy]}
    record = frame_record(frame_id, source, w, h, inference_ms, detections)   # one JSONL line
    annotated = draw_detections(frame_bgr, detections)

Extra fields added by this package (not in spec v0.1): "range_m", the median depth inside the
middle of the box, when a depth image is given to `add_ranges` (None if no valid depth), and
"rejected": true for a box that `free_standing` found to be part of a wall.

False hits: the model also fires on patterns painted on a wall. A person stands in front of the
background, a pattern does not, so `free_standing` looks for the depth step at both sides of
the thing in the box. It is an interim filter: one function, switched by one node parameter.

Per-frame detection only: no tracking, no confirmation over frames (planned by the detection
team). Ultralytics runs offline (YOLO_OFFLINE=1): no network calls at runtime.
"""

from __future__ import annotations

import os
import time
from datetime import datetime, timezone

import numpy as np

PERSON_CLASS_ID = 0


class SurvivorDetector:
    """YOLO person detector. `model` may be injected for tests (anything with .predict)."""

    def __init__(self, weights: str, conf: float = 0.403, imgsz: int = 416,
                 device: str = 'cpu', model=None) -> None:
        self.conf, self.imgsz, self.device = conf, imgsz, device
        if model is None:
            os.environ.setdefault('YOLO_OFFLINE', '1')   # before importing Ultralytics
            from ultralytics import YOLO
            model = YOLO(weights)
        self.model = model
        self.last_inference_ms = 0.0

    def detect(self, frame_bgr: np.ndarray) -> list[dict]:
        """Run the model on one BGR frame; return spec v0.1 detection dicts (person only)."""
        t0 = time.perf_counter()
        result = self.model.predict(frame_bgr, conf=self.conf, classes=[PERSON_CLASS_ID],
                                    imgsz=self.imgsz, device=self.device, verbose=False)[0]
        self.last_inference_ms = (time.perf_counter() - t0) * 1e3
        out = []
        for k, box in enumerate(result.boxes):
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
            out.append({'det_id': k, 'class_name': 'person',
                        'confidence': round(float(box.conf), 4),
                        'bbox_xyxy': [round(v, 1) for v in (x1, y1, x2, y2)],
                        'bbox_center': [round((x1 + x2) / 2, 1), round((y1 + y2) / 2, 1)]})
        return out


def add_ranges(detections: list[dict], depth_m: np.ndarray | None) -> list[dict]:
    """Add "range_m" to each detection: median valid depth in the middle half of its box."""
    for d in detections:
        d['range_m'] = None
        if depth_m is None:
            continue
        x1, y1, x2, y2 = d['bbox_xyxy']
        sx, sy = depth_m.shape[1], depth_m.shape[0]
        w, h = x2 - x1, y2 - y1
        c0, c1 = int(max(0, x1 + w / 4)), int(min(sx, x2 - w / 4) + 1)
        r0, r1 = int(max(0, y1 + h / 4)), int(min(sy, y2 - h / 4) + 1)
        patch = depth_m[r0:r1, c0:c1]
        valid = patch[np.isfinite(patch) & (patch > 0)]
        if valid.size:
            d['range_m'] = round(float(np.median(valid)), 2)
    return detections


def free_standing(box, depth_m: np.ndarray, focal_px: float, step_m: float = 0.15,
                  min_width_m: float = 0.08) -> bool:
    """Is the thing in the box separate from what is around it (not a pattern on a wall)?

    In 16 image rows across the box, the surface in the box is followed to the left and to the
    right, up to half a box width past the box. The row counts when the surface ends on both
    sides (a depth step of step_m, or the image border), what lies beyond is farther away on at
    least one side, and it is at least min_width_m wide (a leg is about 0.12 m). True when half
    of the rows count, or when the box has too little depth to tell. Not caught: the free end of
    a wall, seen from its narrow side; the survivor tagger ignores it, it knows the walls.

    Args:
        box: (x1, y1, x2, y2) in pixels.
        depth_m: depth image in metres; 0, NaN and inf = no reading, taken as far away.
        focal_px: focal length in pixels.
    """
    height, width = depth_m.shape
    x1, y1, x2, y2 = (float(v) for v in box)
    half = (x2 - x1) / 2
    left, right = int(max(0, x1 - half)), int(min(width, x2 + half + 1))
    rows = np.unique(np.linspace(max(0, y1 + 0.1 * (y2 - y1)),
                                 min(height - 1, y1 + 0.75 * (y2 - y1)), 16).astype(int))
    z = depth_m[rows][:, left:right].astype(float)
    known = np.isfinite(z) & (z > 0)
    a, b = int(max(0, x1 - left)), int(min(z.shape[1], x2 - left + 1))
    inside = z[:, a:b][known[:, a:b]]
    if inside.size < 30:
        return True
    near = float(np.percentile(inside, 20))         # distance of the thing in the box
    z = np.where(known, z, 20.0)
    gap = 3                                         # px: a step is measured over this distance
    counted = good = 0
    for row in z:
        on_it = np.flatnonzero(np.abs(row[a:b] - near) < 0.35)
        if on_it.size < 3:
            continue
        counted += 1
        centre = a + int(on_it[on_it.size // 2])
        change = row[gap:] - row[:-gap]             # change[i]: from column i to column i + gap
        to_right = np.flatnonzero(np.abs(change[centre:]) > step_m)
        to_left = np.flatnonzero(np.abs(change[:max(0, centre - gap + 1)]) > step_m)
        behind = False
        if to_right.size:
            end = centre + int(to_right[0])
            behind = change[end] > 0
        elif right >= width:
            end = row.size - 1
        else:
            continue
        if to_left.size:
            start = int(to_left[-1]) + gap
            behind = behind or change[start - gap] < 0
        elif left <= 0:
            start = 0
        else:
            continue
        good += behind and (end - start) * near / focal_px >= min_width_m
    return counted > 0 and good >= 0.5 * counted


def frame_record(frame_id: int, source: str, width: int, height: int, inference_ms: float,
                 detections: list[dict]) -> dict:
    """One detection-output record (spec v0.1; video_time_s is None for a live camera)."""
    return {'frame_id': frame_id, 'source': source, 'video_time_s': None,
            'timestamp_utc': datetime.now(timezone.utc).isoformat(timespec='milliseconds')
            .replace('+00:00', 'Z'),
            'frame_width': width, 'frame_height': height,
            'inference_ms': round(inference_ms, 1), 'detections': detections}


def draw_detections(frame_bgr: np.ndarray, detections: list[dict]) -> np.ndarray:
    """Green boxes with "person 0.87" labels (and range when known) on a copy of the frame;
    a rejected box is a thin grey one, "wall"."""
    import cv2
    img = frame_bgr.copy()
    for d in detections:
        x1, y1, x2, y2 = (int(v) for v in d['bbox_xyxy'])
        if d.get('rejected'):
            cv2.rectangle(img, (x1, y1), (x2, y2), (150, 150, 150), 1)
            cv2.putText(img, 'wall', (x1 + 2, y1 + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 150, 150), 1)
            continue
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
        label = f"{d['class_name']} {d['confidence']:.2f}"
        if d.get('range_m') is not None:
            label += f" {d['range_m']:.1f}m"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
        top = max(y1 - th - 6, 0)
        cv2.rectangle(img, (x1, top), (x1 + tw + 4, top + th + 6), (0, 255, 0), -1)
        cv2.putText(img, label, (x1 + 2, top + th + 2), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 0, 0), 1)
    return img
