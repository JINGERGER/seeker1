"""TensorRT runner for the normalized-input Fast-FoundationStereo 20-26-39 export."""
from pathlib import Path

import numpy as np
import torch


ENGINE_PATH = Path.home() / '.cache/seeker-fast-foundation/20-26-39/b4_480x288_i4_d192.engine'


class FastStereoTRT:
    def __init__(self, path=ENGINE_PATH):
        import tensorrt as trt

        self.logger = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(path.read_bytes())
        if self.engine is None:
            raise RuntimeError(f'Could not load the local TensorRT engine: {path}')
        self.context = self.engine.create_execution_context()
        for name, channels in [('left_image', 3), ('right_image', 3), ('disparity', 1)]:
            shape = tuple(self.engine.get_tensor_shape(name))
            if shape != (4, channels, 288, 480) or self.engine.get_tensor_dtype(name) != trt.float32:
                raise ValueError(f'Unexpected TensorRT binding {name}: {shape}')
        self.mean = torch.tensor([123.675, 116.28, 103.53], device='cuda').reshape(1, 3, 1, 1)
        self.std = torch.tensor([58.395, 57.12, 57.375], device='cuda').reshape(1, 3, 1, 1)
        self.result = torch.empty((4, 1, 288, 480), dtype=torch.float32, device='cuda')

    def __call__(self, left, right):
        left = ((left - self.mean) / self.std).contiguous()
        right = ((right - self.mean) / self.std).contiguous()
        for name, tensor in [('left_image', left), ('right_image', right), ('disparity', self.result)]:
            if not self.context.set_tensor_address(name, tensor.data_ptr()):
                raise RuntimeError(f'Could not bind {name}')
        if not self.context.execute_async_v3(torch.cuda.current_stream().cuda_stream):
            raise RuntimeError('TensorRT inference failed')
        disparity = self.result[:, 0].cpu().numpy()
        if not np.isfinite(disparity).any():
            raise RuntimeError('TensorRT returned no finite disparities')
        return disparity
