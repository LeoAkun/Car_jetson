"""Run traffic-light inference on image files."""

import argparse
import json
from pathlib import Path

import cv2

from .detector import Detector, DetectorConfig
from .engine import TensorRTRunner


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", type=Path, required=True)
    parser.add_argument("--image", type=Path, action="append", required=True)
    parser.add_argument("--roi", type=float, nargs=4, default=[0, 0, 1, 1])
    parser.add_argument("--confidence", type=float, default=0.5)
    args = parser.parse_args()

    detector = Detector(
        TensorRTRunner(args.engine),
        DetectorConfig(confidence_threshold=args.confidence),
    )
    for path in args.image:
        frame = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if frame is None:
            raise RuntimeError(f"cannot open image: {path}")
        print(json.dumps({"image": str(path), **detector.detect(frame, args.roi).to_dict()}))


if __name__ == "__main__":
    main()
