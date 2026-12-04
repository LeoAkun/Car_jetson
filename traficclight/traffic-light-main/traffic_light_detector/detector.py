"""Single-frame RED/GREEN/UNKNOWN traffic-light detector."""

from dataclasses import dataclass, field
import math

import cv2
import numpy as np

from .contract import OUTPUT_SHAPE


@dataclass
class DetectorConfig:
    confidence_threshold: float = 0.5
    class_mapping: dict[int, str] = field(
        default_factory=lambda: {0: "RED", 2: "GREEN"}
    )

    def __post_init__(self):
        if not 0.0 <= self.confidence_threshold <= 1.0:
            raise ValueError("confidence_threshold must be between 0 and 1")
        if self.class_mapping != {0: "RED", 2: "GREEN"}:
            raise ValueError("the S2TLD model contract requires 0=RED and 2=GREEN")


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
    if not isinstance(frame, np.ndarray) or frame.dtype != np.uint8:
        raise ValueError("frame must be a uint8 numpy array")
    if frame.ndim != 3 or frame.shape[2] != 3 or frame.size == 0:
        raise ValueError("frame must be a non-empty BGR image")
    if len(roi) != 4:
        raise ValueError("roi must contain x0, y0, x1 and y1")
    rx0, ry0, rx1, ry1 = map(float, roi)
    if not (0.0 <= rx0 < rx1 <= 1.0 and 0.0 <= ry0 < ry1 <= 1.0):
        raise ValueError("roi coordinates must satisfy 0 <= x0 < x1 <= 1 and y alike")
    height, width = frame.shape[:2]
    x0, y0 = round(rx0 * width), round(ry0 * height)
    x1, y1 = round(rx1 * width), round(ry1 * height)
    crop = frame[y0:y1, x0:x1]
    if crop.size == 0:
        raise ValueError("roi is empty after conversion to pixels")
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


def decode_candidates(output: np.ndarray, transform: Transform, config: DetectorConfig):
    detections = []
    for row in output.reshape(OUTPUT_SHAPE)[0]:
        x0, y0, x1, y1, confidence, class_id = map(float, row)
        if not all(math.isfinite(value) for value in (x0, y0, x1, y1, confidence, class_id)):
            return [], True
        if confidence < config.confidence_threshold:
            continue
        if not (0.0 <= confidence <= 1.0):
            return [], True
        if not (0.0 <= x0 < x1 <= 640.0 and 0.0 <= y0 < y1 <= 640.0):
            return [], True
        rounded_class_id = round(class_id)
        if abs(class_id - rounded_class_id) > 1e-3:
            return [], True
        color = config.class_mapping.get(rounded_class_id)
        if color is None:
            return [], True
        detections.append(
            Observation(color, confidence, transform.restore((x0, y0, x1, y1)))
        )
    return detections, False


def summarize_candidates(detections, malformed=False):
    if malformed:
        return Observation("UNKNOWN", 0.0, None)
    if not detections:
        return Observation("UNKNOWN", 0.0, None)
    if len({item.state for item in detections}) != 1:
        return Observation("UNKNOWN", 0.0, None)
    selected = max(detections, key=lambda item: item.confidence)
    return Observation(selected.state, selected.confidence, selected.bbox)


def decode(output: np.ndarray, transform: Transform, config: DetectorConfig):
    detections, malformed = decode_candidates(output, transform, config)
    return summarize_candidates(detections, malformed)


class Detector:
    def __init__(self, runner, config=None):
        self.runner = runner
        self.config = config or DetectorConfig()

    def detect(self, frame, roi=(0.0, 0.0, 1.0, 1.0)):
        observation, _ = self.detect_with_candidates(frame, roi)
        return observation

    def detect_with_candidates(self, frame, roi=(0.0, 0.0, 1.0, 1.0)):
        pixels, transform = prepare(frame, roi)
        detections, malformed = decode_candidates(
            self.runner.infer(pixels), transform, self.config
        )
        return summarize_candidates(detections, malformed), detections
