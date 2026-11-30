"""Minimal TensorRT runner for the traffic-light model."""

from pathlib import Path

import numpy as np

from .contract import INPUT_SHAPE, OUTPUT_SHAPE, read_engine


class TensorRTRunner:
    def __init__(self, engine_path: Path):
        import tensorrt as trt
        import torch

        self.logger = trt.Logger(trt.Logger.ERROR)
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(read_engine(engine_path))
        if self.engine is None:
            raise RuntimeError("engine deserialization failed")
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
