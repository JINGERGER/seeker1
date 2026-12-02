# Jetson Orin 模型依赖

已验证的布局为 `~/ros2_ws/src/seeker1`，ROS 2 Humble，Jetson AGX Orin，CUDA 12.6，TensorRT 10.3。启动器使用 `ROS_DOMAIN_ID`，未设置时取 11。图形显示依赖 RViz2，离线单对点云查看器使用系统 Python 的 VTK。命令行启动各演示不依赖桌面图标。需要桌面入口时执行 `~/ros2_ws/src/seeker1/script/install_stereo_shortcuts.py`。

## Fast 四路

1. 安装与 JetPack 兼容、能访问 CUDA 的 PyTorch 和 torchvision，以及系统 TensorRT Python 绑定和 `trtexec`。实测使用 NVIDIA PyTorch 2.5.0a0（nv24.08）。使用系统 Python 创建能访问这些依赖的独立环境：

   ```bash
   /usr/bin/python3 -m venv --system-site-packages ~/.venvs/seeker-fs
   ~/.venvs/seeker-fs/bin/python -m pip install numpy==1.26.4 timm==1.0.15 einops omegaconf safetensors onnx==1.17.0 imageio scipy pyyaml
   ~/.venvs/seeker-fs/bin/python -c 'import cv2,torch,torchvision,tensorrt; assert torch.cuda.is_available()'
   ```

2. 在新检出的上游版本应用 batch size 导出补丁：

   ```bash
   git clone https://github.com/NVlabs/Fast-FoundationStereo.git ~/Fast-FoundationStereo
   git -C ~/Fast-FoundationStereo checkout a290ba04c1b3ad1ec41a33974a157b2917b624d4
   git -C ~/Fast-FoundationStereo apply --unidiff-zero ~/ros2_ws/src/seeker1/doc/orin/fast-batch4.patch
   ```

3. 从 [上游权重说明](https://github.com/NVlabs/Fast-FoundationStereo#weights-and-trade-off) 获取 `20-26-39/model_best_bp2_serialize.pth`，放在 `~/Fast-FoundationStereo/weights/20-26-39/`。实测文件 SHA-256 为 `d147587849b3482dd2921eef60dc2cd9e12690735612e91ee2782a92f8d1c59e`。按 [README](../../README.md) 的导出和编译命令在目标 Orin 生成引擎，再运行实时或单帧演示。

## 原版 FoundationStereo 对照

只在使用原版单对、原版四对或 Fast 与原版对照测速时需要以下步骤。

```bash
git clone https://github.com/NVlabs/FoundationStereo.git ~/FoundationStereo
git -C ~/FoundationStereo checkout 6e8806816b533e4d13ddbb95ffa907b797060a62
git -C ~/FoundationStereo apply --unidiff-zero ~/ros2_ws/src/seeker1/doc/orin/foundation-offline.patch
```

从 [上游模型说明](https://github.com/NVlabs/FoundationStereo#model-weights) 获取 `11-33-40` 的 `cfg.yaml` 和 `model_best_bp2.pth`，放在 `~/.cache/seeker-foundationstereo/pretrained_models/11-33-40/`。以下命令从已知版本的训练 checkpoint 提取推理张量，生成启动器使用的文件。

```bash
cd ~/.cache/seeker-foundationstereo/pretrained_models/11-33-40
~/.venvs/seeker-fs/bin/python - <<'PY'
from pathlib import Path
import hashlib
import torch
from safetensors.torch import save_file

path = Path('model_best_bp2.pth')
digest = hashlib.sha256()
with path.open('rb') as stream:
    for block in iter(lambda: stream.read(4 << 20), b''):
        digest.update(block)
if digest.hexdigest() != '8d7850b9dc68d1366722a02a39745704b1db41471211be6abd93ef463727e6be':
    raise ValueError('Unexpected checkpoint SHA-256')
state = torch.load(path, map_location='cpu', weights_only=False)['model']
save_file({k: v.contiguous().clone() for k, v in state.items()}, 'model_best_bp2.safetensors')
PY
```
