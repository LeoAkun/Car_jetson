#!/usr/bin/env python3
"""Run the MVP detector over an image directory and save annotated images."""

import argparse
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import statistics
import sys
import time

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from traffic_light_detector import Detector, DetectorConfig, load_config, verify_engine
from traffic_light_detector.engine import TensorRTRunner


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp"}
COLORS = {
    "RED": (0, 0, 255),
    "GREEN": (0, 220, 0),
    "UNKNOWN": (0, 215, 255),
}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--engine", type=Path)
    parser.add_argument("--input-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--jpeg-quality", type=int, default=95)
    args = parser.parse_args()
    if args.warmup < 0:
        parser.error("--warmup must be non-negative")
    if not 1 <= args.jpeg_quality <= 100:
        parser.error("--jpeg-quality must be between 1 and 100")
    if args.input_dir.resolve() == args.output_dir.resolve():
        parser.error("output directory must differ from input directory")
    return args


def draw_observation(frame, observation, candidates=None):
    canvas = frame.copy()
    height, width = canvas.shape[:2]
    scale = max(0.65, min(width, height) / 900.0)
    thickness = max(2, round(scale * 3))
    candidates = candidates if candidates is not None else (
        [observation] if observation.bbox else []
    )
    for candidate in candidates:
        color = COLORS[candidate.state]
        label = f"{candidate.state}  confidence={candidate.confidence:.3f}"
        x0, y0, x1, y1 = candidate.bbox
        x0 = max(0, min(width - 1, int(x0)))
        y0 = max(0, min(height - 1, int(y0)))
        x1 = max(0, min(width - 1, int(x1)))
        y1 = max(0, min(height - 1, int(y1)))
        cv2.rectangle(canvas, (x0, y0), (x1, y1), color, thickness)
        text_size, baseline = cv2.getTextSize(
            label, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness
        )
        text_y = y0 - 8
        if text_y - text_size[1] - baseline < 0:
            text_y = min(height - baseline - 1, y0 + text_size[1] + baseline + 8)
        text_x = min(x0, max(0, width - text_size[0] - 10))
        box_top = max(0, text_y - text_size[1] - baseline - 5)
        box_right = min(width - 1, text_x + text_size[0] + 10)
        box_bottom = min(height - 1, text_y + baseline + 3)
        cv2.rectangle(canvas, (text_x, box_top), (box_right, box_bottom), color, -1)
        cv2.putText(
            canvas,
            label,
            (text_x + 5, text_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            (255, 255, 255),
            thickness,
            cv2.LINE_AA,
        )
    if not candidates or observation.state == "UNKNOWN":
        label = f"OVERALL {observation.state}  confidence={observation.confidence:.3f}"
        color = COLORS[observation.state]
        text_size, baseline = cv2.getTextSize(
            label, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness
        )
        cv2.rectangle(
            canvas,
            (0, 0),
            (min(width - 1, text_size[0] + 20), text_size[1] + baseline + 18),
            color,
            -1,
        )
        cv2.putText(
            canvas,
            label,
            (10, text_size[1] + 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            (0, 0, 0),
            thickness,
            cv2.LINE_AA,
        )
    return canvas


def percentile(values, fraction):
    ordered = sorted(values)
    index = round((len(ordered) - 1) * fraction)
    return ordered[index]


def main():
    args = parse_args()
    runtime = load_config(args.config, args.engine)
    verify_engine(runtime)

    images = sorted(
        path
        for path in args.input_dir.rglob("*")
        if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
    )
    if not images:
        raise RuntimeError(f"no images found under {args.input_dir}")

    args.output_dir.mkdir(parents=True, exist_ok=True)
    detector = Detector(
        TensorRTRunner(runtime.engine_path, runtime.engine_sha256),
        DetectorConfig(runtime.confidence_threshold, runtime.class_mapping),
    )

    first_frame = cv2.imread(str(images[0]), cv2.IMREAD_COLOR)
    if first_frame is None:
        raise RuntimeError(f"cannot decode image: {images[0]}")
    for _ in range(args.warmup):
        detector.detect(first_frame, runtime.roi)

    rows = []
    state_counts = {"RED": 0, "GREEN": 0, "UNKNOWN": 0}
    failures = []
    inference_ms = []
    batch_started = time.perf_counter()

    for index, image_path in enumerate(images, start=1):
        relative = image_path.relative_to(args.input_dir)
        output_path = args.output_dir / relative.with_suffix(".jpg")
        frame = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if frame is None:
            failures.append({"image": str(relative), "error": "decode_failed"})
            continue

        started_ns = time.perf_counter_ns()
        observation, candidates = detector.detect_with_candidates(frame, runtime.roi)
        elapsed_ms = (time.perf_counter_ns() - started_ns) / 1_000_000
        inference_ms.append(elapsed_ms)
        state_counts[observation.state] += 1

        output_path.parent.mkdir(parents=True, exist_ok=True)
        canvas = draw_observation(frame, observation, candidates)
        if not cv2.imwrite(
            str(output_path),
            canvas,
            [cv2.IMWRITE_JPEG_QUALITY, args.jpeg_quality],
        ):
            failures.append({"image": str(relative), "error": "write_failed"})
            continue

        bbox = list(observation.bbox) if observation.bbox else []
        rows.append(
            {
                "image": str(relative),
                "output": str(output_path.relative_to(args.output_dir)),
                "state": observation.state,
                "confidence": f"{observation.confidence:.6f}",
                "bbox_x1": bbox[0] if bbox else "",
                "bbox_y1": bbox[1] if bbox else "",
                "bbox_x2": bbox[2] if bbox else "",
                "bbox_y2": bbox[3] if bbox else "",
                "inference_ms": f"{elapsed_ms:.3f}",
                "width": frame.shape[1],
                "height": frame.shape[0],
                "candidate_count": len(candidates),
                "candidates_json": json.dumps(
                    [candidate.to_dict() for candidate in candidates],
                    ensure_ascii=False,
                    separators=(",", ":"),
                ),
            }
        )
        if index == 1 or index % 25 == 0 or index == len(images):
            print(
                f"processed={index}/{len(images)} "
                f"red={state_counts['RED']} green={state_counts['GREEN']} "
                f"unknown={state_counts['UNKNOWN']}",
                flush=True,
            )

    csv_path = args.output_dir / "results.csv"
    fieldnames = [
        "image",
        "output",
        "state",
        "confidence",
        "bbox_x1",
        "bbox_y1",
        "bbox_x2",
        "bbox_y2",
        "inference_ms",
        "width",
        "height",
        "candidate_count",
        "candidates_json",
    ]
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    total_seconds = time.perf_counter() - batch_started
    summary = {
        "status": "PASS" if not failures and len(rows) == len(images) else "FAIL",
        "created_at": datetime.now(timezone.utc).isoformat(),
        "scope": "offline annotated validation-set inference",
        "input_dir": str(args.input_dir),
        "output_dir": str(args.output_dir),
        "image_count": len(images),
        "written_count": len(rows),
        "failures": failures,
        "state_counts": state_counts,
        "engine": str(runtime.engine_path),
        "engine_sha256": runtime.engine_sha256,
        "class_mapping": {str(key): value for key, value in runtime.class_mapping.items()},
        "confidence_threshold": runtime.confidence_threshold,
        "roi": list(runtime.roi),
        "warmups": args.warmup,
        "inference_ms": {
            "mean": statistics.fmean(inference_ms),
            "p50": statistics.median(inference_ms),
            "p95": percentile(inference_ms, 0.95),
            "max": max(inference_ms),
        },
        "batch_seconds": total_seconds,
        "results_csv": str(csv_path),
    }
    summary_path = args.output_dir / "summary.json"
    summary_path.write_text(
        json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if summary["status"] == "PASS" else 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as error:
        print(f"ERROR: {type(error).__name__}: {error}", file=sys.stderr)
        raise SystemExit(2)
