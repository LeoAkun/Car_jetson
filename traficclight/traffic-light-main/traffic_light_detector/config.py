"""Load and validate the frozen MVP detector configuration."""

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path


@dataclass(frozen=True)
class RuntimeConfig:
    engine_path: Path
    engine_sha256: str
    class_mapping: dict[int, str]
    confidence_threshold: float
    roi: tuple[float, float, float, float]
    input_name: str
    output_name: str
    input_shape: tuple[int, int, int, int]
    output_shape: tuple[int, int, int]


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_config(path: Path, engine_override: Path | None = None) -> RuntimeConfig:
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    mapping = {int(key): str(value) for key, value in payload["class_mapping"].items()}
    config = RuntimeConfig(
        engine_path=Path(engine_override or payload["engine_path"]),
        engine_sha256=str(payload["engine_sha256"]),
        class_mapping=mapping,
        confidence_threshold=float(payload["confidence_threshold"]),
        roi=tuple(map(float, payload["roi"])),
        input_name=str(payload["input_name"]),
        output_name=str(payload["output_name"]),
        input_shape=tuple(map(int, payload["input_shape"])),
        output_shape=tuple(map(int, payload["output_shape"])),
    )
    if config.class_mapping != {0: "RED", 1: "GREEN"}:
        raise ValueError("class mapping must be exactly 0=RED, 1=GREEN")
    if not 0.0 <= config.confidence_threshold <= 1.0:
        raise ValueError("confidence threshold must be between 0 and 1")
    x0, y0, x1, y1 = config.roi
    if not (0.0 <= x0 < x1 <= 1.0 and 0.0 <= y0 < y1 <= 1.0):
        raise ValueError("invalid ROI")
    if config.input_name != "images" or config.output_name != "output0":
        raise ValueError("unexpected TensorRT tensor names")
    if config.input_shape != (1, 3, 640, 640):
        raise ValueError("unexpected input shape")
    if config.output_shape != (1, 300, 6):
        raise ValueError("unexpected output shape")
    if len(config.engine_sha256) != 64:
        raise ValueError("engine_sha256 must be a SHA-256 hex digest")
    return config


def verify_engine(config: RuntimeConfig) -> None:
    if not config.engine_path.is_file():
        raise FileNotFoundError(f"engine not found: {config.engine_path}")
    actual = sha256_file(config.engine_path)
    if actual != config.engine_sha256:
        raise RuntimeError(
            f"engine SHA-256 mismatch: expected {config.engine_sha256}, got {actual}"
        )
