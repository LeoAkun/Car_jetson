"""Validated traffic-light results encoded as one JSON object per line."""

import json
import math
from numbers import Integral, Real


RESULT_FIELDS = {"state", "confidence", "bbox"}
VALID_STATES = {"RED", "GREEN", "UNKNOWN"}
MAX_RESULT_LINE_SIZE = 4096


def normalize_result(result: dict) -> dict:
    """Return the strict three-field MVP wire representation."""

    if not isinstance(result, dict):
        raise ValueError("result must be a JSON object")
    if set(result) != RESULT_FIELDS:
        raise ValueError(
            "result fields must be exactly state, confidence and bbox"
        )

    state = result["state"]
    if not isinstance(state, str) or state not in VALID_STATES:
        raise ValueError("state must be RED, GREEN or UNKNOWN")

    confidence_value = result["confidence"]
    if isinstance(confidence_value, bool) or not isinstance(confidence_value, Real):
        raise ValueError("confidence must be a number")
    confidence = float(confidence_value)
    if not math.isfinite(confidence) or not 0.0 <= confidence <= 1.0:
        raise ValueError("confidence must be finite and between 0 and 1")

    bbox_value = result["bbox"]
    if not isinstance(bbox_value, (list, tuple)):
        raise ValueError("bbox must be an array")
    if len(bbox_value) not in (0, 4):
        raise ValueError("bbox must be empty or contain four coordinates")

    bbox = []
    if bbox_value:
        for coordinate in bbox_value:
            if isinstance(coordinate, bool) or not isinstance(coordinate, Integral):
                raise ValueError("bbox coordinates must be integers")
            coordinate = int(coordinate)
            if coordinate < 0:
                raise ValueError("bbox coordinates must not be negative")
            bbox.append(coordinate)
        x1, y1, x2, y2 = bbox
        if x1 >= x2 or y1 >= y2:
            raise ValueError("bbox must satisfy x1 < x2 and y1 < y2")

    if state == "UNKNOWN":
        return {"state": state, "confidence": 0.0, "bbox": []}
    if not bbox:
        raise ValueError("RED and GREEN results require a bounding box")
    return {"state": state, "confidence": confidence, "bbox": bbox}


def encode_result(result: dict) -> bytes:
    normalized = normalize_result(result)
    return (
        json.dumps(
            normalized,
            ensure_ascii=False,
            separators=(",", ":"),
            allow_nan=False,
        ).encode("utf-8")
        + b"\n"
    )


class ResultParser:
    def __init__(self, max_line_size: int = MAX_RESULT_LINE_SIZE):
        if max_line_size <= 0:
            raise ValueError("max_line_size must be positive")
        self.max_line_size = max_line_size
        self.buffer = bytearray()

    def feed(self, data: bytes):
        self.buffer.extend(data)
        results = []
        while b"\n" in self.buffer:
            line, _, rest = self.buffer.partition(b"\n")
            self.buffer = bytearray(rest)
            if line:
                if len(line) > self.max_line_size:
                    self.buffer.clear()
                    raise ValueError("result line is too large")
                results.append(json.loads(line.decode("utf-8")))
        if len(self.buffer) > self.max_line_size:
            self.buffer.clear()
            raise ValueError("result line is too large")
        return results

    def finish(self):
        """Reject a stream that ends in the middle of a JSON line."""

        if self.buffer:
            buffered = len(self.buffer)
            self.buffer.clear()
            raise ValueError(
                f"truncated result line at end of stream: {buffered} buffered bytes"
            )
