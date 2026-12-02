# Seeker1 · Jetson AGX Orin / ROS 2 Humble

`orin` 分支提供四路鱼眼图像、设备原生视差和基于 FoundationStereo 的深度估计。C++ 驱动使用 nvJPEG 解码、CUDA 去畸变，只为已订阅的镜头处理图像。四向点云可以在同一个 RViz 窗口中查看，固定坐标系为 `imu`。

## 编译与相机准备

已验证环境为 Jetson AGX Orin、Ubuntu 22.04 / L4T 36.x、ROS 2 Humble、CUDA 12.6，以及带 `cudawarping` 的 OpenCV 4.10。使用 USB 3 连接相机，检查 `lsusb -d 2207:0000` 和设备访问权限。

从新工作空间开始：

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/ros2_ws/src
git clone --branch orin --single-branch https://github.com/JINGERGER/seeker1.git ~/ros2_ws/src/seeker1
cd ~/ros2_ws
sudo apt install libyaml-cpp-dev libusb-1.0-0-dev
colcon build --packages-select seeker --symlink-install
source ~/ros2_ws/install/seeker/share/seeker/local_setup.bash
```

## 选择演示

在仓库根目录运行下表命令。点云启动器自动启动或复用相机驱动，ROS 域默认是 11，可通过 `ROS_DOMAIN_ID` 覆盖。切换模式时先关闭当前实时 RViz，让启动器释放相机。Fast 和原版网络需要先准备模型环境；Fast 还需要在目标 Orin 上构建 TensorRT 引擎。[模型与环境准备](doc/orin/setup.md)

| 目标 | 命令 | 输出 |
|---|---|---|
| 实时查看设备原生深度 | `./script/start_foundation_stereo.sh --native-live` | 四向 RViz 点云，颜色表示深度 |
| 实时查看 Fast 四向彩色点云，每对 90° | `./script/start_foundation_stereo.sh --live --fov 90` | 四向 RViz 点云，颜色取自鱼眼图像 |
| 保存一帧 Fast 四向结果 | `./script/start_foundation_stereo.sh --fast` | 四组深度、有效掩码、PLY 点云及总览图 |
| 用原版 FoundationStereo 做单对或四对对照 | `./script/start_foundation_stereo.sh` 或追加 `--four-pairs` | 单帧深度与点云 |

**两个视场参数分别控制不同的画面。** Fast 实时模式的 `--fov` 指每对虚拟双目的水平角度，默认 **68°**。四个相邻方向的中心大约相隔 90°，可用 **90°** 观察扇区边缘。`undistort_fov_scale` 调整驱动发布的单镜头预览；双目模型从同步的原始鱼眼图重新投影。

**本机实测供选型参考。** 在同一台 AGX Orin 的黑色沙发场景中，两种模式都输出 480 × 288、68° 的四向视图。原生模式收到约 **10 组/秒**同步点云，Fast 模式约 **1 组/秒**。Fast 在选取的黑色靠背区域保留了更多有效深度。这里统计的是四路都到齐的点云更新率；单路相机帧率和 TensorRT 预热后的纯推理耗时另计。

## 只看相机图像

在一个终端启动驱动：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/seeker/share/seeker/local_setup.bash
export ROS_DOMAIN_ID=11
ros2 launch seeker 1seeker.launch.py
```

在第二个终端加载相同环境并查看左路：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/seeker/share/seeker/local_setup.bash
export ROS_DOMAIN_ID=11
ros2 run seeker seeker-preview left
```

可将 `left` 换成 `right`、`bright` 或 `bleft`；预览窗口按 `q` 关闭。默认 C++ 驱动输出 `/fisheye_rect/{left,right,bright,bleft}/image_raw/compressed`。只订阅一个镜头时，驱动只为该路去畸变和编码。

### 常用启动参数

以下默认值对应 `ros2 launch seeker 1seeker.launch.py`。

| 参数 | 默认值 | 作用 |
|---|---|---|
| `undistort_fov_scale` / `undistort_scale` | `1.5` / `0.5` | 预览视场缩放 / 输出尺寸缩放 |
| `undistort_jpeg_quality` | `80` | 去畸变 JPEG 编码质量 |
| `pub_fisheye_raw` | `false` | 启用四路 `/fisheye/*/image_raw` 和设备原始 JPEG `/all/compressed` |
| `pub_disparity_img` | `false` | 启用四个方向的 `16UC1` 原始视差图 `/*/disparity/image_raw` |
| `pub_disparity` / `use_depth` | `false` / `false` | 发布视差消息 / 启动深度发布。要从启动时输出米制深度图，同时传入 `pub_disparity:=true use_depth:=true` |
| `pub_imu` | `false` | 启用 `/imu_data_raw` |
| `use_undistort` | `false` | 启用额外的 Python 去畸变节点；其原始图像输入需 `pub_fisheye_raw:=true` |
| `undistort_pub_raw` | `false` | Python 去畸变节点发布未压缩的校正图像，需同时启用上一行的节点和输入 |
| `max_pending_frames` | `2` | 发布线程最多保留的待处理图像组数；队列满时淘汰最旧一组，`0` 表示不限 |
| `profile_frames` | `false` | 每处理 100 组采样一次耗时、队列峰值和累计淘汰组数 |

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
source /opt/ros/humble/setup.bash
cd ~/ros2_ws/src/seeker1
bash script/seeker_hw_self_check.sh -- use_undistort:=true pub_fisheye_raw:=true
```

该脚本会启动自己的驱动，并检查可选的 Python 去畸变节点，运行前请先关闭正在占用相机的演示。脚本检查 USB 识别、节点、话题和帧率，最终给出 `PASS/WARN/FAIL` 汇总。详见 [doc/HW_SELF_CHECK.md](./doc/HW_SELF_CHECK.md)。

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

## ROS 1 Noetic 安装指南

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

