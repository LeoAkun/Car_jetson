"""Single-frame RED/GREEN/UNKNOWN traffic-light detector."""

from dataclasses import dataclass

import cv2
import numpy as np

from .contract import OUTPUT_SHAPE


@dataclass
class DetectorConfig:
    confidence_threshold: float = 0.5


@dataclass
class Observation:
    state: str
    confidence: float
    bbox: tuple[int, int, int, int] | None

    def to_dict(self):
        return {
            "state": self.state,
            "confidence": self.confidence,
            "bbox": list(self.bbox) if self.bbox else [],
        }


@dataclass
class Transform:
    crop: tuple[int, int, int, int]
    scaled_width: int
    scaled_height: int
    left: int
    top: int

    def restore(self, bbox):
        x0, y0, x1, y1 = self.crop
        sx = self.scaled_width / (x1 - x0)
        sy = self.scaled_height / (y1 - y0)
        bx0, by0, bx1, by1 = bbox
        return (
            round((bx0 - self.left) / sx + x0),
            round((by0 - self.top) / sy + y0),
            round((bx1 - self.left) / sx + x0),
            round((by1 - self.top) / sy + y0),
        )


def prepare(frame: np.ndarray, roi):
    height, width = frame.shape[:2]
    rx0, ry0, rx1, ry1 = roi
    x0, y0 = round(rx0 * width), round(ry0 * height)
    x1, y1 = round(rx1 * width), round(ry1 * height)
    crop = frame[y0:y1, x0:x1]
    ratio = min(640 / crop.shape[0], 640 / crop.shape[1])
    scaled_width = round(crop.shape[1] * ratio)
    scaled_height = round(crop.shape[0] * ratio)
    left = (640 - scaled_width) // 2
    top = (640 - scaled_height) // 2
    pixels = np.full((640, 640, 3), 114, np.uint8)
    pixels[top:top + scaled_height, left:left + scaled_width] = cv2.resize(
        crop, (scaled_width, scaled_height)
    )
    pixels = np.ascontiguousarray(
        pixels[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32
    )
    pixels /= 255.0
    return pixels, Transform((x0, y0, x1, y1), scaled_width, scaled_height, left, top)


def decode(output: np.ndarray, transform: Transform, config: DetectorConfig):
    detections = []
    for row in output.reshape(OUTPUT_SHAPE)[0]:
        x0, y0, x1, y1, confidence, class_id = map(float, row)
        if confidence < config.confidence_threshold:
            continue
        color = {0: "RED", 1: "GREEN"}.get(round(class_id))
        if color is None:
            continue
        detections.append((confidence, color, transform.restore((x0, y0, x1, y1))))
    if not detections:
        return Observation("UNKNOWN", 0.0, None)
    confidence, color, bbox = max(detections, key=lambda item: item[0])
    return Observation(color, confidence, bbox)


class Detector:
    def __init__(self, runner, config=None):
        self.runner = runner
        self.config = config or DetectorConfig()

    def detect(self, frame, roi=(0.0, 0.0, 1.0, 1.0)):
        pixels, transform = prepare(frame, roi)
        return decode(self.runner.infer(pixels), transform, self.config)
