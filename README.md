# Orin 分支 — Jetson AGX Orin 平台优化

> **当前分支**：`orin` | 平台：NVIDIA Jetson AGX Orin · L4T 36.x · CUDA 12.x · ROS2 Humble

本分支在 ROS2 Humble 支持的基础上，针对 **Jetson AGX Orin** 平台进行了深度 GPU 优化，主要贡献：

- ✅ **GPU JPEG 解码**：使用 nvJPEG 替换 CPU `cv::imdecode`，异步解码队列消除回调阻塞
- ✅ **GPU 去畸变**：将 Python `cv2.remap` 替换为 C++ `cv::cuda::remap`，消除跨进程传输和 Python 节点全部开销
- ✅ **减少 cudaMemcpy**：GPU → Image 一次拷贝（原来需经过 cv::Mat 中转两次）
- ✅ **CPU 占用大幅下降**：~75% → **~20%**，帧率从 ~16 Hz 提升至 **~20 Hz**，延迟从 ~1s 降至 **<50ms**
- ✅ **硬件自检脚本**：`script/seeker_hw_self_check.sh` 一键验收整条 ROS2 管线
- ✅ **图像去畸变**：实现了 MEI (Mei Unified Omnidirectional) 相机模型的正确去畸变算法
- ✅ **压缩图像输出**：去畸变后以 JPEG 压缩发布，带宽从 ~18 MB/s 降至 ~1-2 MB/s
- ✅ **NumPy 2.x 兼容**：移除 cv_bridge 依赖，直接用 numpy 做 ROS↔OpenCV 转换
- ✅ **视差转深度**：支持将视差图转换为度量深度图，带运行时开关
- ✅ **最小化默认话题**：所有非必要话题（视差/深度/IMU/原始鱼眼）默认关闭，按需开启

### Orin 平台环境要求

- **NVIDIA Jetson AGX Orin**（或同系列）
- **L4T 36.x**（Ubuntu 22.04）
- **ROS2 Humble**
- **CUDA 12.x**（L4T 自带）
- `sudo apt install libyaml-cpp-dev`

## ROS2 快速开始

```bash
# 编译
cd ~/ros2_ws
colcon build --packages-select seeker --symlink-install

# 启动（基础模式，默认只输出去畸变压缩图像）
ros2 launch seeker 1seeker.launch.py

# 自定义视场（推荐 1.5-2.5，越大视野越宽）
ros2 launch seeker 1seeker.launch.py undistort_fov_scale:=2.0

# 同时发布未压缩原始图像
ros2 launch seeker 1seeker.launch.py undistort_pub_raw:=true

# 启用所有话题
ros2 launch seeker 1seeker.launch.py pub_fisheye_raw:=true pub_disparity_img:=true pub_disparity:=true pub_imu:=true

# 运行时启用深度图输出
ros2 param set /disparity_to_depth enabled true
```

**参数说明：**

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `use_undistort` | `true` | 是否启用去畸变节点 |
| `undistort_fov_scale` | `1.5` | 视场缩放（>1.0 视野变宽） |
| `undistort_jpeg_quality` | `80` | 压缩图像 JPEG 质量（1-100） |
| `undistort_pub_raw` | `false` | 是否同时发布未压缩原始图像 |
| `pub_fisheye_raw` | `false` | 是否发布原始鱼眼图像和 `/all/compressed` |
| `pub_disparity_img` | `false` | 是否发布视差原始图像 |
| `pub_disparity` | `false` | 是否发布视差消息 |
| `pub_imu` | `false` | 是否发布 IMU 数据 |
| `use_depth` | `false` | 是否启动时就启用深度图转换 |
| `max_pending_frames` | `2` | 最多保留的待处理图像组数。满时淘汰最旧的一组，四路共享时间戳。`0` 恢复无上限队列。 |
| `profile_frames` | `false` | 每处理 100 组输出一次主机端耗时采样、队列峰值和累计淘汰组数。 |

图像话题按订阅处理。只订阅左路时，驱动仅为左路去畸变和编码；订阅其余镜头后会自动开始处理对应图像。

**默认输出话题（最小模式）：**
- `/fisheye_rect/{left,right,bright,bleft}/image_raw/compressed` - 去畸变 JPEG 压缩图像 ⭐

**可选话题（按需启用）：**
- `/fisheye_rect/{left,right,bright,bleft}/image_raw` - 去畸变未压缩图像（`undistort_pub_raw:=true`）
- `/fisheye/{left,right,bright,bleft}/image_raw` - 原始鱼眼图像（`pub_fisheye_raw:=true`）
- `/{front,right,back,left}/disparity` - 视差消息（`pub_disparity:=true`）
- `/{front,right,back,left}/disparity/image_raw` - 视差图像（`pub_disparity_img:=true`）
- `/{front,right,back,left}/depth/image_raw` - 深度图（`use_depth:=true`）
- `/imu_data_raw` - IMU 数据（`pub_imu:=true`）

## Orin 四向实时演示

在 Jetson 上完成 Seeker 包构建后，原生实时模式可直接用系统 Python、ROS 2 Humble 和 RViz2 运行。神经网络模式的依赖、模型版本及适配步骤见 [Orin 部署说明](doc/orin/setup.md)。使用 Fast 四向实时点云查看每对 90° 的效果：

```bash
~/ros2_ws/src/seeker1/script/start_foundation_stereo.sh --live --fov 90
```

默认虚拟水平视场为 68°。该参数同时作用于四对双目的重映射表及点云投影内参。单路预览可在已加载工作空间环境的终端运行 `ros2 run seeker seeker-preview left`。

## 在 Orin 上验证 FoundationStereo 单对深度

当前集成使用原版 FoundationStereo ViT-S（11-33-40）。采集程序从同一个 `/all/compressed` 包提取 `cam2/bright` 和 `cam3/bleft`。它依据 MEI 内参和相机外参，把原始图重映射到一对水平校正的 480 × 288 虚拟相机，默认水平视场 68°。预览的 `undistort_fov_scale` 与双目实验的视场可以独立设置。

本机相机使用 ROS 域 11。驱动启动时需带 `pub_fisheye_raw:=true`，一台相机只启动一个驱动。已运行时可直接在第二个终端采样：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/seeker/share/seeker/local_setup.bash
export ROS_DOMAIN_ID=11
sample_dir=~/seeker-stereo-samples/$(date +%Y%m%d-%H%M%S)
ros2 run seeker capture_foundation_pair.py "$sample_dir"
~/.venvs/seeker-fs/bin/python ~/ros2_ws/src/seeker1/script/run_foundation_pair.py "$sample_dir"
```

启动相机的命令为 `ros2 launch seeker 1seeker.launch.py undistort_fov_scale:=3.5 pub_fisheye_raw:=true`。采集成功后样本目录包含原始设备 JPEG、校正后的左右 PNG、投影有效掩码、内参、基线、图像时间戳及特征点的垂直偏差统计。推理阶段离线运行，使用本机 `~/FoundationStereo` 和已提取的纯张量权重。默认迭代 16 次，并在同一像对上执行预热、3 次正向计时和 1 次反向一致性检查。

`foundation/depth_m.npy` 为以米为单位的左虚拟相机光轴深度，无效值为 NaN。`valid.png` 标出通过投影和左右一致性检查的像素。`metrics.json` 含覆盖率和推理耗时。`preview.jpg` 以 0.2–3 米的固定色标显示结果，超出色标的有效深度保留在数组中。

一键启动器还会打开彩色点云窗口。左键拖动旋转，滚轮缩放，中键拖动平移。每组结果的 `foundation/cloud.ply` 保存通过深度检查的点，颜色取自校正后的左图。坐标单位为米，在虚拟左相机的光学坐标系中 X 向右、Y 向下、Z 向前。可用以下命令重新查看已保存的点云：

```bash
/usr/bin/python3 -s ~/ros2_ws/src/seeker1/script/foundation_cloud.py "$sample_dir/foundation/cloud.ply"
```

运行 `~/ros2_ws/src/seeker1/script/start_foundation_stereo.sh --four-pairs` 可以从同一帧计算四个相邻方向的深度。模型加载一次，以 batch size 4 各执行一次正向和反向推理。程序打开四方向预览拼图，按相机对将深度、有效掩码、点云及虚拟相机位姿保存到 `foundation_four/`。每个点云使用对应虚拟左相机的光学坐标系。`--no-open` 可用于无桌面采集，附加 `--compare` 可在相同输入上测量预热后的逐对和合批耗时（各三轮）。

Fast 四路模式使用本机编译的 Fast-FoundationStereo `20-26-39` TensorRT FP16 引擎。可双击桌面「Seeker 四向深度（Fast）」，或执行：

```bash
~/ros2_ws/src/seeker1/script/start_foundation_stereo.sh --fast
```

每个同步帧用 batch size 4 正向推理一次，再反向推理一次。输入为 480 × 288，迭代 4 次，最大视差 192 px。输出在该次采集的 `fast_foundation_four/`，与原版分开。命令行加 `--no-open` 可跳过 GUI。下面的命令复用已有采集，并在相同输入和一致性阈值下，与原版四路模型交替测速；报告里的 `4` 是原版 batch 4，`fast` 是 Fast batch 4。

```bash
~/.venvs/seeker-fs/bin/python ~/ros2_ws/src/seeker1/script/run_foundation_four.py "$sample_dir" --fast --compare
```

本机引擎目录为 `~/.cache/seeker-fast-foundation/20-26-39/`。引擎要求两个形状均为 `(4,3,288,480)` 的 RGB 张量，调用时按 ImageNet 均值、标准差归一化。引擎内的 FP16 策略与本机 TensorRT/GPU 相关。原版入口 `--four-pairs` 使用 PyTorch。

连续演示可双击桌面「Seeker 实时四向点云」，或运行 `~/ros2_ws/src/seeker1/script/start_foundation_stereo.sh --live`。TensorRT 引擎和校正映射保持常驻，每次取最新的一张同步原始图推理四个方向。RViz 订阅 `/seeker/fast_live/{left_right,right_bright,bright_bleft,bleft_left}`，固定坐标系为 `imu`。关闭实时 RViz 窗口或在启动终端按 Ctrl+C 可结束演示。

原生深度演示使用 `~/ros2_ws/src/seeker1/script/start_foundation_stereo.sh --native-live`。先关闭正在运行的 Fast 实时 RViz，以释放一键程序持有的相机锁。启动器启用四路原生 16UC1 视差，将设备模型的有效视差转换成米制深度，并按 SDK 的针孔虚拟相机坐标重投影到与 Fast 相同的 68° 视场。RViz 订阅 `/seeker/native_live/{left_right,right_bright,bright_bleft,bleft_left}`，点的颜色表示深度。该模式使用同一设备时间戳的四路视差，直接运行在系统 Python 环境。

更换 JetPack 或重建引擎时，本机 Fast 仓库的单文件导出器已支持 `--batch_size`：

```bash
cd ~/Fast-FoundationStereo
engine_dir=~/.cache/seeker-fast-foundation/20-26-39
mkdir -p "$engine_dir"
~/.venvs/seeker-fs/bin/python scripts/make_single_onnx.py \
  --model_dir weights/20-26-39/model_best_bp2_serialize.pth --save_path "$engine_dir" \
  --height 288 --width 480 --batch_size 4 --valid_iters 4 --max_disp 192 --onnx_name b4_480x288_i4_d192
/usr/src/tensorrt/bin/trtexec --onnx="$engine_dir/b4_480x288_i4_d192.onnx" \
  --fp16 --skipInference --builderOptimizationLevel=2 --memPoolSize=workspace:3072 \
  --saveEngine="$engine_dir/b4_480x288_i4_d192.partial.engine" && \
  mv "$engine_dir/b4_480x288_i4_d192.partial.engine" "$engine_dir/b4_480x288_i4_d192.engine"
```

测距验收时，把纹理目标平面放在已量好的位置，在 `left.png` 上选取目标内部区域。例如在推理命令末尾添加 `--roi 220 120 30 30 --reference-m 1.0`，即可输出该区域的深度中位数及其相对实测值的有符号误差。参数中的距离应是沿虚拟相机光轴的实测距离；示例数值需按现场替换。

## 硬件自检

```bash
cd ~/ros2_ws/src/seeker1
chmod +x script/seeker_hw_self_check.sh
./script/seeker_hw_self_check.sh
```

脚本会自动检查 USB 识别、节点启动、关键话题是否存在及帧率，最终给出 `PASS/WARN/FAIL` 汇总。详见 [doc/HW_SELF_CHECK.md](./doc/HW_SELF_CHECK.md)。

GPU 优化细节参见 [doc/gpu_jpeg_decode_optimization.md](./doc/gpu_jpeg_decode_optimization.md)。

> 📄 完整流水线说明、标定方法和故障排查请参阅 [ROS2_SEEKER.md](./ROS2_SEEKER.md)

---





## 售后支持请添加微信

微信号：ShiYuan_Seeker

需要技术支持麻烦添加下客服微信，淘宝等平台不允许提供第三方联系方式，请不要再淘宝问技术支持相关问题，一律不回也不做任何技术支持

![](https://img.shields.io/badge/ROS-Noetic-brightgreen)  
![](https://img.shields.io/badge/LICENSE-MIT-green.svg)

深圳市视元智能科技有限公司 seeker系列产品ROS SDK

为Seeker系列摄像头设计的开发套件，支持ROS1 Noetic环境下的多模态数据获取与处理。

## 📦 安装指南

### 环境要求

+ **Ubuntu 20.04**
+ **ROS Noetic** ([安装教程](http://wiki.ros.org/noetic/Installation/Ubuntu))
+ sudo apt install libusb-1.0-0-dev
+ pip3 install pyusb numpy ruamel.yaml

### 安装步骤

1. **创建工作空间**：

mkdir -p ~/catkin_ws/src

2. **克隆项目仓库**：

cd ~/catkin_ws/src && git clone http://gitee.com/nochain/seeker1.git

增加视差转深度图代码

git clone [https://github.com/skohlbr/disparity_image_proc.git](https://github.com/skohlbr/disparity_image_proc.git)

3. **编译项目**：

catkin_make -DCMAKE_BUILD_TYPE=Release

4. **设置环境变量**

source ~/catkin_ws/devel/setup.bash

或者：echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc

5. **安装解畸变包**

dpkg -i  ~/catkin_ws/src/seeker1/deb/ros-noetic-image-undistort_0.0.0-0focal_amd64.deb

## 🔌 硬件连接

1. 使用USB3.0 Type-C线连接设备
2. 设置设备权限 sudo vim /etc/udev/rules.d/99-seeker.rules，增加udev规则

```plain
SUBSYSTEM=="usb", ATTR{idVendor}=="2207", ATTR{idProduct}=="0000", MODE="0666"
```

‌**重新加载udev规则**‌

```bash
sudo udevadm control --reload && sudo udevadm trigger
```

**然后拔插一下设备**

## 🚀 快速开始

基础数据流（鱼眼图像+IMU+视差图）

```bash
roslaunch seeker 1seeker_nodelet.launch
```

## 其他例程运行前准备：（标定参数读取）

确保模块可以正常使用，usb访问没有权限问题，执行以下命令，从模块读取标定参数并生成配置文件：

```bash
python3 ~/catkin_ws/src/seeker/scripts/1get_kalibr_info.py
```

+ ‌**输出文件路径**：生成的标定参数文件默认保存至`/tmp/kalibr_cam_chain.yaml`

### 3.3.3. 配置文件部署‌

将生成的标定文件复制到目标配置目录：

```plain
cp /tmp/kalibr_cam_chain.yaml ~/catkin_ws/src/seeker/config/seeker_omni_depth/
```

+ ‌**依赖关系**：后续拼接、解畸变等流程需基于此文件进行参数初始化‌。

## 📂 Launch文件说明

### 图像查看

```bash
# 启动基础数据流（鱼眼图像 + 视差图 + IMU）
roslaunch seeker 1seeker_nodelet.launch  
```

**rqt_gui 导入**

rosrun rqt_gui rqt_gui然后在perspectives里面点击import一个一个导入 ~/catkin_ws/src/seeker/gui的全部gui文件。然后perspectives选择seeker。查看原始图像和视差图。

![img](doc/img/image0.jpg)

### 全景拼接

**运行**

```plain
roslaunch seeker 2concat_nodelet.launch concat_method:=3
注意，开启后需要隔一会（几秒钟）才会出图
话题为 /concat_undistort_node/image
可以用rqt_image_view进行查看
```

**效果**

concat_method:=0

简单拼接的360全景图

![img](doc/img/concat_360.jpeg)

concat_method:=1 融合拼接BEV图

(blend_weight) 融合权重值，调整范围(从0.7调到0）(bev_ground_height)地面相对于模块的高度，例如(-1.0米)设置为(-1.0)(bev_fx) 虚拟摄像头焦距

![img](doc/img/concat_bev.jpeg)

concat_method:=2融合拼接360全景图

![img](doc/img/concat_3602.jpeg) 

(blend_weight) 融合权重值，调整范围(从0.7调到0）(pano_radius) 半径大小

concat_method:=3融合拼接720全景图

![img](doc/img/concat_720.jpeg) 

(blend_weight) 融合权重值，调整范围(从0.7调到0）(pano_radius) 半径大小


### 图像解畸变

**运行**

```bash
roslaunch seeker 3undistort_nodelet.launch
```

**rqt_gui查看**

rosrun rqt_gui rqt_gui然后perspectives选择undistort。查看解畸变后的图。

**效果**![img](doc/img/undistort.jpeg)

### 深度图

```plain
roslaunch seeker 4depth_image.launch
```

然后可以查看下面四个话题：

| /front/depth/image_raw |
| --- |
| /right/depth/image_raw |
| /back/depth/image_raw |
| /left/depth/image_raw |


![img](doc/img/depth.jpeg)

### 点云

```plain
roslaunch seeker 5point_cloud.launch
```

用rviz进行查看：

若要查看话题/front/points2，Fixed Frame调整为/depth0

若要查看话题/right/points2，Fixed Frame调整为/depth1

若要查看话题/back/points2，Fixed Frame调整为/depth2

若要查看话题/left/points2，Fixed Frame调整为/depth3

![img](doc/img/pointcloud.jpeg)

> _@深圳市视元智能科技有限公司_
>

## 售后支持请添加微信

微信号：ShiYuan_Seeker

