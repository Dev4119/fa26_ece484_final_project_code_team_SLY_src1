from __future__ import annotations

from dataclasses import dataclass
import time

import numpy as np


try:
    import cv2
except ImportError:
    cv2 = None


@dataclass(frozen=True)
class Detection:
    label: str
    confidence: float
    x: int
    y: int
    width: int
    height: int


class InferenceThrottle:
    def __init__(self, rate_hz: float):
        self._period_sec = 0.0 if rate_hz <= 0.0 else 1.0 / rate_hz
        self._last_sec = 0.0

    def ready(self) -> bool:
        now = time.monotonic()
        if now - self._last_sec < self._period_sec:
            return False
        self._last_sec = now
        return True


def clamp_box(box: Detection, width: int, height: int) -> Detection | None:
    x1 = max(0, min(width - 1, int(box.x)))
    y1 = max(0, min(height - 1, int(box.y)))
    x2 = max(0, min(width, int(box.x + box.width)))
    y2 = max(0, min(height, int(box.y + box.height)))
    if x2 <= x1 or y2 <= y1:
        return None
    return Detection(box.label, box.confidence, x1, y1, x2 - x1, y2 - y1)


def non_max_suppression(detections: list[Detection], overlap_threshold: float) -> list[Detection]:
    if not detections:
        return []

    boxes = np.array(
        [[det.x, det.y, det.x + det.width, det.y + det.height, det.confidence] for det in detections],
        dtype=np.float32,
    )
    x1 = boxes[:, 0]
    y1 = boxes[:, 1]
    x2 = boxes[:, 2]
    y2 = boxes[:, 3]
    scores = boxes[:, 4]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()
    picked: list[int] = []

    while order.size > 0:
        idx = int(order[-1])
        picked.append(idx)
        order = order[:-1]
        if order.size == 0:
            break

        xx1 = np.maximum(x1[idx], x1[order])
        yy1 = np.maximum(y1[idx], y1[order])
        xx2 = np.minimum(x2[idx], x2[order])
        yy2 = np.minimum(y2[idx], y2[order])
        w = np.maximum(0.0, xx2 - xx1)
        h = np.maximum(0.0, yy2 - yy1)
        overlap = (w * h) / np.maximum(areas[order], 1.0)
        order = order[overlap <= overlap_threshold]

    return [detections[idx] for idx in picked]


def draw_detections(image: np.ndarray, detections: list[Detection], color: tuple[int, int, int]) -> np.ndarray:
    output = image.copy()
    if cv2 is None:
        return output

    height, width = output.shape[:2]
    for detection in detections:
        box = clamp_box(detection, width, height)
        if box is None:
            continue
        x1 = box.x
        y1 = box.y
        x2 = box.x + box.width
        y2 = box.y + box.height
        label = f'{box.label} {box.confidence:.2f}'
        cv2.rectangle(output, (x1, y1), (x2, y2), color, 2)
        label_size, _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        label_h = label_size[1] + 8
        label_w = label_size[0] + 8
        label_y = max(label_h, y1)
        cv2.rectangle(output, (x1, label_y - label_h), (x1 + label_w, label_y), color, -1)
        cv2.putText(
            output,
            label,
            (x1 + 4, label_y - 5),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
    return output


def draw_status(image: np.ndarray, text: str, color: tuple[int, int, int] = (0, 180, 255)) -> np.ndarray:
    output = image.copy()
    if cv2 is None:
        return output
    cv2.rectangle(output, (8, 8), (min(output.shape[1] - 1, 8 + 12 * len(text)), 42), (0, 0, 0), -1)
    cv2.putText(output, text, (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2, cv2.LINE_AA)
    return output
