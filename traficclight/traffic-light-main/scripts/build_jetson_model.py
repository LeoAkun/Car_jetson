#!/usr/bin/env python3
"""Export the traffic-light checkpoint and build a basic TensorRT engine."""

import argparse
import ast
import importlib
import sys
import types
from pathlib import Path


def load_legacy_model(source: Path, legacy_root: Path):
    import torch

    package_root = legacy_root.resolve() / "ultralytics"
    parsed = ast.parse((package_root / "__init__.py").read_text())
    version = next(
        ast.literal_eval(node.value)
        for node in parsed.body
        if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "__version__" for target in node.targets)
    )
    package = types.ModuleType("ultralytics")
    package.__file__ = str(package_root / "__init__.py")
    package.__path__ = [str(package_root)]
    package.__version__ = version
    sys.modules["ultralytics"] = package
    importlib.import_module("ultralytics.nn.tasks")

    checkpoint = torch.load(source, map_location="cpu", weights_only=False)
    model = checkpoint.get("ema") or checkpoint["model"]
    model = model.float().eval().cuda()

    from ultralytics.nn.modules import C2f, Detect, v10Detect

    for module in model.modules():
        if isinstance(module, Detect):
            module.dynamic = False
            module.export = True
            module.format = "onnx"
            if isinstance(module, v10Detect):
                module.max_det = 300
        elif isinstance(module, C2f):
            module.forward = module.forward_split
    return model


def export_onnx(source: Path, legacy_root: Path, output_dir: Path):
    import torch

    model = load_legacy_model(source, legacy_root)
    pixels = torch.zeros((1, 3, 640, 640), device="cuda")
    torch.onnx.export(
        model,
        pixels,
        str(output_dir / "traffic_light.onnx"),
        opset_version=13,
        input_names=["images"],
        output_names=["output0"],
    )


def build_engine(output_dir: Path):
    import tensorrt as trt

    logger = trt.Logger(trt.Logger.INFO)
    builder = trt.Builder(logger)
    network = builder.create_network(0)
    parser = trt.OnnxParser(network, logger)
    if not parser.parse_from_file(str(output_dir / "traffic_light.onnx")):
        raise RuntimeError("TensorRT cannot parse traffic_light.onnx")
    serialized = builder.build_serialized_network(
        network, builder.create_builder_config()
    )
    if serialized is None:
        raise RuntimeError("TensorRT engine build failed")
    (output_dir / "traffic_light.engine").write_bytes(bytes(serialized))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=["export", "build"])
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--legacy-root", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    if args.stage == "export":
        export_onnx(args.source, args.legacy_root, args.output_dir)
    else:
        build_engine(args.output_dir)


if __name__ == "__main__":
    main()
