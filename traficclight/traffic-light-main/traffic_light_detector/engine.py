"""Minimal TensorRT runner for the traffic-light model."""

from pathlib import Path

import numpy as np

from .contract import INPUT_SHAPE, OUTPUT_SHAPE, read_engine
from .config import sha256_file


class TensorRTRunner:
    def __init__(self, engine_path: Path, expected_sha256: str | None = None):
        import tensorrt as trt
        import torch

        engine_path = Path(engine_path)
        if expected_sha256 is not None:
            actual_sha256 = sha256_file(engine_path)
            if actual_sha256 != expected_sha256:
                raise RuntimeError(
                    f"engine SHA-256 mismatch: expected {expected_sha256}, "
                    f"got {actual_sha256}"
                )
        self.logger = trt.Logger(trt.Logger.ERROR)
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(read_engine(engine_path))
        if self.engine is None:
            raise RuntimeError("engine deserialization failed")
        tensor_names = {
            self.engine.get_tensor_name(index)
            for index in range(self.engine.num_io_tensors)
        }
        if tensor_names != {"images", "output0"}:
            raise RuntimeError(f"unexpected engine tensors: {sorted(tensor_names)}")
        if tuple(self.engine.get_tensor_shape("images")) != INPUT_SHAPE:
            raise RuntimeError("unexpected engine input shape")
        if tuple(self.engine.get_tensor_shape("output0")) != OUTPUT_SHAPE:
            raise RuntimeError("unexpected engine output shape")
        if self.engine.get_tensor_dtype("images") != trt.float32:
            raise RuntimeError("engine input must be FP32")
        if self.engine.get_tensor_dtype("output0") != trt.float32:
            raise RuntimeError("engine output must be FP32")
        self.context = self.engine.create_execution_context()
        self.input = torch.empty(INPUT_SHAPE, device="cuda", dtype=torch.float32)
        self.output = torch.empty(OUTPUT_SHAPE, device="cuda", dtype=torch.float32)
        self.context.set_tensor_address("images", self.input.data_ptr())
        self.context.set_tensor_address("output0", self.output.data_ptr())

    def infer(self, pixels: np.ndarray) -> np.ndarray:
        import torch

        self.input.copy_(torch.from_numpy(pixels))
        if not self.context.execute_async_v3(torch.cuda.current_stream().cuda_stream):
            raise RuntimeError("TensorRT execution failed")
        torch.cuda.synchronize()
        return self.output.cpu().numpy()
