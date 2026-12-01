"""Run traffic-light inference on image files."""

import argparse
import json
from pathlib import Path

import cv2

from .detector import Detector, DetectorConfig
from .config import load_config
from .engine import TensorRTRunner


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--engine", type=Path)
    parser.add_argument("--image", type=Path, action="append", required=True)
    parser.add_argument("--roi", type=float, nargs=4)
    parser.add_argument("--confidence", type=float)
    args = parser.parse_args()

    if args.config:
        runtime = load_config(args.config, args.engine)
        engine = runtime.engine_path
        expected_sha256 = runtime.engine_sha256
        roi = args.roi or runtime.roi
        confidence = (
            runtime.confidence_threshold
            if args.confidence is None
            else args.confidence
        )
        class_mapping = runtime.class_mapping
    else:
        if args.engine is None:
            parser.error("--engine is required when --config is not supplied")
        engine = args.engine
        expected_sha256 = None
        roi = args.roi or (0.0, 0.0, 1.0, 1.0)
        confidence = 0.5 if args.confidence is None else args.confidence
        class_mapping = {0: "RED", 1: "GREEN"}

    detector = Detector(
        TensorRTRunner(engine, expected_sha256),
        DetectorConfig(
            confidence_threshold=confidence,
            class_mapping=class_mapping,
        ),
    )
    for path in args.image:
        frame = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if frame is None:
            raise RuntimeError(f"cannot open image: {path}")
        print(json.dumps({"image": str(path), **detector.detect(frame, roi).to_dict()}))


if __name__ == "__main__":
    main()
