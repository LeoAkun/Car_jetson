#!/usr/bin/env python3
"""Verify the frozen traffic-light detector against labeled image files."""

import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import time

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from traffic_light_detector import Detector, DetectorConfig, load_config, verify_engine
from traffic_light_detector.engine import TensorRTRunner


EXPECTED_STATES = {"RED", "GREEN", "UNKNOWN"}


def parse_case(value: str):
    try:
        expected, image = value.split("=", 1)
    except ValueError as error:
        raise argparse.ArgumentTypeError("case must use STATE=/absolute/image.jpg") from error
    expected = expected.upper()
    if expected not in EXPECTED_STATES:
        raise argparse.ArgumentTypeError(f"unsupported expected state: {expected}")
    return expected, Path(image)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--engine", type=Path)
    parser.add_argument("--case", type=parse_case, action="append", required=True)
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--repeat", type=int, default=20)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.warmup < 0 or args.repeat < 1:
        parser.error("--warmup must be non-negative and --repeat must be positive")
    states = [expected for expected, _ in args.case]
    if sorted(states) != sorted(EXPECTED_STATES):
        parser.error("provide exactly one RED, one GREEN and one UNKNOWN case")
    return args


def validate_result(expected, result, threshold):
    if set(result) != {"state", "confidence", "bbox"}:
        return "result schema is not state/confidence/bbox"
    if result["state"] != expected:
        return f"expected {expected}, got {result['state']}"
    if expected == "UNKNOWN":
        if result["confidence"] != 0.0 or result["bbox"] != []:
            return "UNKNOWN must have confidence=0.0 and bbox=[]"
    else:
        if result["confidence"] < threshold:
            return "detected state is below the configured threshold"
        if len(result["bbox"]) != 4:
            return "detected state must contain a four-value bbox"
    return None


def main():
    args = parse_args()
    runtime = load_config(args.config, args.engine)
    verify_engine(runtime)

    cases = []
    for expected, path in args.case:
        frame = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if frame is None:
            raise RuntimeError(f"cannot decode image: {path}")
        cases.append((expected, path, frame))

    detector = Detector(
        TensorRTRunner(runtime.engine_path, runtime.engine_sha256),
        DetectorConfig(runtime.confidence_threshold, runtime.class_mapping),
    )

    for index in range(args.warmup):
        detector.detect(cases[index % len(cases)][2], runtime.roi)

    failures = []
    case_reports = []
    durations_ms = []
    for expected, path, frame in cases:
        results = []
        for _ in range(args.repeat):
            started_ns = time.perf_counter_ns()
            result = detector.detect(frame, runtime.roi).to_dict()
            durations_ms.append((time.perf_counter_ns() - started_ns) / 1_000_000)
            results.append(result)
            error = validate_result(expected, result, runtime.confidence_threshold)
            if error:
                failures.append(f"{path}: {error}")
        states = Counter(result["state"] for result in results)
        case_reports.append(
            {
                "image": str(path),
                "expected": expected,
                "runs": args.repeat,
                "state_counts": dict(sorted(states.items())),
                "first_result": results[0],
                "repeatable": all(result == results[0] for result in results[1:]),
            }
        )
        if not case_reports[-1]["repeatable"]:
            failures.append(f"{path}: repeated inference changed its result")

    report = {
        "status": "PASS" if not failures else "FAIL",
        "scope": "MVP step-1 labeled still-image verification",
        "engine": str(runtime.engine_path),
        "engine_sha256": runtime.engine_sha256,
        "class_mapping": {str(key): value for key, value in runtime.class_mapping.items()},
        "confidence_threshold": runtime.confidence_threshold,
        "roi": list(runtime.roi),
        "warmups": args.warmup,
        "inferences": len(cases) * args.repeat,
        "inference_ms": {
            "min": min(durations_ms),
            "mean": sum(durations_ms) / len(durations_ms),
            "max": max(durations_ms),
        },
        "cases": case_reports,
        "failures": failures,
    }
    rendered = json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered, encoding="utf-8")
    print(rendered, end="")
    return 0 if report["status"] == "PASS" else 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as error:
        print(f"ERROR: {type(error).__name__}: {error}", file=sys.stderr)
        raise SystemExit(2)
