# hobot_stereonet 项目完整说明文档

本文档基于当前工程源码阅读整理，用于帮助开发、部署、调试和二次开发该双目深度估计示例。

> 当前源码包名为 `hobot_stereonet_new`，但部分 README 与 launch 文件仍使用安装包/历史包名 `hobot_stereonet`。使用源码编译时请特别留意“包名差异与已知注意事项”章节。

## 1. 项目定位

`hobot_stereonet` 是 D-Robotics / Horizon RDK X5 平台上的 ROS 2 双目深度估计示例包。项目通过双目相机获取左右目图像，调用地瓜机器人 BPU/DNN 运行时执行 StereoNet 深度学习模型推理，输出左目视差图，并进一步换算成深度图和三维点云。

典型用途包括：

- RDK X5 上实时双目深度估计。
- 发布深度图、伪彩色可视化图和 PointCloud2 点云。
- Web 端或 RViz2 端观察深度估计结果。
- 使用本地图片做离线回灌推理。
- 检查双目相机基线对齐效果。
- 采集矫正后的双目图像和 IMU 数据。

## 2. 支持平台与运行环境

### 2.1 目标平台

| 项目 | 说明 |
| --- | --- |
| 主要平台 | RDK X5 |
| 系统 | Ubuntu 22.04 |
| ROS 版本 | ROS 2 Humble / TogetheROS Humble |
| 推理硬件 | Horizon / D-Robotics BPU |
| 模型运行时 | Horizon hbDNN / hbrt / ucp 相关库 |

### 2.2 源码中的平台适配

[CMakeLists.txt](CMakeLists.txt) 通过 `PLATFORM_S100` 宏区分平台：

- 未定义 `PLATFORM_S100` 时默认按 X5 编译，定义 `PLATFORM_X5`，链接 `dnn`、`cnn_intf`、`hbrt_bayes_aarch64`。
- 定义 `PLATFORM_S100` 时定义 `PLATFORM_S100`，链接 `dnn`、`ucp`、`hbucp`。

## 3. 目录结构

```text
.
├── CMakeLists.txt
├── package.xml
├── README.md
├── PROJECT_DOCUMENTATION.md
├── include/
│   ├── blockqueue.h
│   ├── dnn_platform/dnn_platform.h
│   ├── image_conversion.h
│   ├── pcl_filter.h
│   ├── stereo_rectify.h
│   ├── stereonet_component.h
│   ├── stereonet_intra_sub.h
│   └── stereonet_process.h
├── src/
│   ├── data_collection.cpp
│   ├── image_conversion.cpp
│   ├── node.cpp
│   ├── stereonet_component.cpp
│   ├── stereonet_intra_sub.cpp
│   ├── stereonet_process.cpp
│   └── stereonet_sub_node.cpp
├── launch/
│   ├── stereonet_model.launch.py
│   ├── stereonet_model_component.launch.py
│   ├── stereonet_model_web_visual*.launch.py
│   └── stereonet_offline_infer.launch.py
├── config/
│   ├── stereo.yaml
│   ├── stereo_*.yaml
│   ├── model.hbm
│   ├── ds2.hbm
│   ├── DStereoV2.1.bin
│   ├── x5baseplus_alldata_woIsaac.bin
│   └── x5baseplus_alldata_woIsaac_yuv444.bin
├── data/
│   ├── left000000.png ... left000004.png
│   └── right000000.png ... right000004.png
├── tools/
│   ├── CMakeLists.txt
│   ├── package.xml
│   └── stereonet_matcher.cpp
├── script/
│   ├── render.py
│   └── evaluate_depth.py
└── img/
    └── 文档插图与结果示例
```

主要目录说明：

| 路径 | 作用 |
| --- | --- |
| [include/](include/) | C++ 头文件，包含 ROS 节点、DNN 推理封装、图像转换、双目矫正、点云过滤等模块。 |
| [src/](src/) | C++ 实现文件，包含主节点、推理流程、订阅发布逻辑、数据采集节点。 |
| [launch/](launch/) | ROS 2 launch 文件，支持单独模型、Web 可视化、组件方式、离线推理、不同相机组合。 |
| [config/](config/) | 模型文件、相机标定文件、双目配置文件。 |
| [data/](data/) | 本地图片回灌推理的示例左右目图片。 |
| [tools/](tools/) | 离线/ROS 双目基线对齐检查工具。 |
| [script/](script/) | Python 辅助脚本，主要用于深度图/视差图渲染和深度结果观察。 |
| [img/](img/) | README 使用的结果截图、工具截图和格式说明图。 |

## 4. 构建产物与源码模块

### 4.1 ROS 包信息

[package.xml](package.xml) 中定义：

| 字段 | 值 |
| --- | --- |
| package name | `hobot_stereonet_new` |
| version | `2.3.3` |
| build type | `ament_cmake` |
| license | Apache License 2.0 |
| maintainer | huaiyu zhang |

### 4.2 CMake 构建目标

[CMakeLists.txt](CMakeLists.txt) 主要构建以下目标：

| 目标 | 类型 | 源文件 | 作用 |
| --- | --- | --- | --- |
| `stereonet_model_node` | executable | [src/node.cpp](src/node.cpp)、[src/stereonet_component.cpp](src/stereonet_component.cpp)、[src/stereonet_process.cpp](src/stereonet_process.cpp)、[src/image_conversion.cpp](src/image_conversion.cpp) | 主 StereoNet 推理节点。 |
| `stereonet_model` | shared library | [src/stereonet_component.cpp](src/stereonet_component.cpp)、[src/stereonet_process.cpp](src/stereonet_process.cpp)、[src/image_conversion.cpp](src/image_conversion.cpp) | ROS 2 composable component，插件类为 `stereonet::StereoNetNode`。 |
| `stereonet_model_sub_node` | executable | [src/stereonet_intra_sub.cpp](src/stereonet_intra_sub.cpp)、[src/stereonet_sub_node.cpp](src/stereonet_sub_node.cpp) | 点云订阅测试节点。 |
| `stereonet_model_intra_sub` | shared library | [src/stereonet_intra_sub.cpp](src/stereonet_intra_sub.cpp) | 点云订阅测试组件，插件类为 `stereonet::StereoNetSubNode`。 |
| `data_collection` | executable | [src/data_collection.cpp](src/data_collection.cpp) | 采集矫正图像和 IMU 数据到本地。 |

> 注意：当前 [CMakeLists.txt](CMakeLists.txt) 安装 `stereonet_model_intra_sub_node`，但没有安装 `stereonet_model_sub_node`；如需要使用该普通可执行文件，需要确认安装规则是否符合预期。

## 5. 依赖关系

### 5.1 ROS / C++ 依赖

主要依赖：

- `rclcpp`
- `rclcpp_components`
- `std_msgs`
- `sensor_msgs`
- `cv_bridge`
- `message_filters`
- `ament_cmake`
- `yaml_cpp_vendor`
- OpenCV
- PCL 1.12 / Eigen
- pthread

### 5.2 Horizon / D-Robotics 运行时依赖

X5 默认链接：

- `dnn`
- `cnn_intf`
- `hbrt_bayes_aarch64`
- `alog`
- `gflags`

源码中还使用了 Horizon DNN API，例如：

- `hbDNNInitializeFromFiles`
- `hbDNNGetModelNameList`
- `hbDNNGetModelHandle`
- `hbDNNInfer`
- `hbDNNWaitTaskDone`
- `hbDNNReleaseTask`
- `hbDNNRelease`
- `hbSysFlushMem`
- `hbSysFreeMem`

因此该工程不是纯 PC 可运行工程，主推理节点通常需要在具备 Horizon BPU/DNN 运行时的目标板上运行。

## 6. 核心源码说明

### 6.1 主节点：StereoNetNode

头文件：[include/stereonet_component.h](include/stereonet_component.h)  
实现文件：[src/stereonet_component.cpp](src/stereonet_component.cpp)

`stereonet::StereoNetNode` 是本项目的核心 ROS 节点，继承自 `rclcpp::Node`。主要职责：

1. 读取 ROS 参数。
2. 创建订阅者和发布者。
3. 加载 StereoNet 模型。
4. 初始化双目矫正参数。
5. 接收双目拼接图像。
6. 拆分左右目图像。
7. 可选执行去畸变与极线矫正。
8. 调用 BPU/DNN 进行视差推理。
9. 将视差换算为深度。
10. 发布深度图、可视化图、点云和矫正后的左右目图像。
11. 支持本地图片回灌推理。
12. 支持与外部深度相机结果做可视化对比。

关键成员：

| 成员 | 作用 |
| --- | --- |
| `stereonet_process_` | DNN 模型封装，负责模型加载、推理和后处理。 |
| `inference_que_` | 阻塞队列，缓存待推理的左右目图像。 |
| `work_thread_` | 推理工作线程。 |
| `stereo_image_sub_` | 双目拼接图像订阅者。 |
| `camera_info_sub_` | 相机信息订阅者，可动态更新内参与基线。 |
| `depth_image_pub_` | 深度图发布者。 |
| `visual_image_pub_` | 伪彩色可视化图发布者。 |
| `pointcloud2_pub_` | 点云发布者。 |
| `rectified_image_pub_` / `rectified_right_image_pub_` | 矫正后左右目图像发布者。 |
| `stereo_rectify_list_` | 双目矫正器列表。 |

### 6.2 主入口

[src/node.cpp](src/node.cpp) 是普通可执行节点入口：

1. 调用 `rclcpp::init`。
2. 创建 `stereonet::StereoNetNode`。
3. 读取 `use_usb_camera` 与 `use_local_image` 参数。
4. 若 `use_local_image=true`，启动线程循环调用 `inference_by_image()`。
5. 主线程执行 `rclcpp::spin(node)`。

USB camera 逻辑目前基本被注释，仅保留参数和线程框架。

### 6.3 DNN 推理封装

头文件：[include/stereonet_process.h](include/stereonet_process.h)  
实现文件：[src/stereonet_process.cpp](src/stereonet_process.cpp)

`StereonetProcess` 负责模型加载、输入张量准备、BPU 推理和后处理。

关键流程：

1. `stereonet_init()`
   - 保存后处理类型、最大视差、置信度阈值。
   - 调用 `hbDNNInitializeFromFiles` 加载模型。
   - 获取模型名称列表与模型 handle。
   - 获取模型输入/输出尺寸。
   - 预分配多组输入/输出 tensor。
   - 初始化最多 `MAX_PROCESS_COUNT=5` 组 tensor 复用池。

2. `stereonet_inference()`
   - 获取空闲 tensor。
   - 如果输入不是 NV12，则将 BGR 转为 NV12。
   - 根据模型输入 tensor 类型，将左右目 NV12 数据写入 tensor。
   - 执行 `hbDNNInfer`。
   - 等待 `hbDNNWaitTaskDone`。
   - 刷新输出缓存。
   - 释放 task handle。
   - 根据 `postprocess` 参数选择 `v1`、`v2` 或 `v3` 后处理。
   - 输出 float 类型视差数组 `points`。

3. `stereonet_deinit()`
   - 释放输入/输出 tensor 内存。
   - 释放 DNN packed handle。

### 6.4 图像格式转换

头文件：[include/image_conversion.h](include/image_conversion.h)  
实现文件：[src/image_conversion.cpp](src/image_conversion.cpp)

功能：

- `nv12_to_bgr24_neon`：NV12 转 BGR24，使用 ARM NEON 优化。
- `bgr24_to_nv12_neon`：BGR24 转 NV12，使用 ARM NEON 优化。
- `bgr_to_nv12`：OpenCV Mat BGR 转 NV12。

该模块用于：

- ROS 输入为 NV12 时转换为 BGR 以便拆分和可视化。
- DNN 输入要求 NV12 时，将 BGR 左右目图像转换为 NV12。

### 6.5 双目矫正

头文件：[include/stereo_rectify.h](include/stereo_rectify.h)

`StereoRectify` 是 header-only 双目矫正工具，读取 OpenCV YAML 标定文件中的：

- `cam0` 左相机参数。
- `cam1` 右相机参数。
- 畸变参数。
- 内参。
- 分辨率。
- 右目到左目的外参 `T_cn_cnm1`。
- 相机模型 `pinhole` 或 `fish`。

根据相机模型执行：

- `cv::stereoRectify` + `cv::initUndistortRectifyMap`
- 或 `cv::fisheye::stereoRectify` + `cv::fisheye::initUndistortRectifyMap`

矫正后会从 `Q` 矩阵中提取：

- `camera_fx`
- `camera_fy`
- `camera_cx`
- `camera_cy`
- `base_line`

并在推理线程中使用 `cv::remap` 对左右目图像进行去畸变与极线矫正。

### 6.6 点云过滤

头文件：[include/pcl_filter.h](include/pcl_filter.h)

`pcl_filter::applyfilter()` 对 `sensor_msgs::msg::PointCloud2` 执行：

1. ROS PointCloud2 转 PCL 点云。
2. `pcl::VoxelGrid` 体素降采样。
3. `pcl::StatisticalOutlierRemoval` 统计离群点过滤。
4. PCL 点云转回 ROS PointCloud2。

相关参数：

- `leaf_size`
- `KMean`
- `stdv`
- `need_pcl_filter`

### 6.7 阻塞队列

头文件：[include/blockqueue.h](include/blockqueue.h)

用于主节点订阅回调和推理线程之间传递左右目图像。订阅回调将数据放入 `inference_que_`，工作线程从队列中取出执行推理。当前队列积压超过 5 时会丢弃新帧并打印节流 warning。

### 6.8 数据采集节点

实现文件：[src/data_collection.cpp](src/data_collection.cpp)

`data_collection` 节点用于保存：

- 矫正后左目图像：默认订阅 `/StereoNetNode/rectified_image`。
- 矫正后右目图像：默认订阅 `/StereoNetNode/rectified_right_image`。
- IMU 数据：默认订阅 `/imu_data`。

输出目录：

```text
storage/
├── cam0/data/<timestamp>.png
├── cam1/data/<timestamp>.png
└── imu0/data.csv
```

`data.csv` 每行格式：

```text
timestamp,gx,gy,gz,ax,ay,az
```

### 6.9 点云订阅测试节点

文件：

- [src/stereonet_intra_sub.cpp](src/stereonet_intra_sub.cpp)
- [src/stereonet_sub_node.cpp](src/stereonet_sub_node.cpp)

用于订阅 `/StereoNetNode/stereonet_pointcloud2` 并打印点云消息延迟，适合测试组件内通信或点云发布时间戳。

## 7. 运行数据流

### 7.1 在线相机模式

典型在线流程如下：

```text
双目相机节点
  ↓ 发布 /image_combine_raw
StereoNetNode::stereo_image_cb
  ↓ 识别 encoding，NV12 转 BGR 或读取 BGR8
  ↓ 根据 stereo_combine_mode 拆分左右目
  ↓ 放入 inference_que_
StereoNetNode::inference_func
  ↓ 可选 stereo_rectify
  ↓ StereonetProcess::stereonet_inference
  ↓ 输出视差 points
StereoNetNode::convert_depth
  ↓ 深度 = 1000 * fx * baseline / disparity
StereoNetNode::pub_func
  ├── 发布 /StereoNetNode/stereonet_visual
  ├── 发布 /StereoNetNode/stereonet_depth
  ├── 发布 /StereoNetNode/stereonet_pointcloud2
  ├── 发布 /StereoNetNode/rectified_image
  └── 发布 /StereoNetNode/rectified_right_image
```

### 7.2 本地图片回灌模式

当 `use_local_image=true` 时，[src/node.cpp](src/node.cpp) 会启动线程反复调用 `StereoNetNode::inference_by_image()`。

默认读取命名格式：

```text
left000000.png
right000000.png
left000001.png
right000001.png
...
```

文件读取到不存在时会回到序号 0，并结束本轮 `inference_by_image()` 调用；外层线程等待 2 秒后再次开始。

### 7.3 深度计算公式

代码中深度单位为毫米，计算公式：

```text
depth_mm = 1000 * camera_fx * base_line / disparity
```

其中：

- `camera_fx`：左目或矫正后相机 x 方向焦距，单位像素。
- `base_line`：双目基线，单位米。
- `disparity`：模型输出视差，单位像素。
- 视差小于等于 0 时，深度置为 0。

## 8. ROS 接口

### 8.1 节点名称

默认节点名称：`StereoNetNode`

可通过 launch 参数 `stereo_node_name` 修改。

### 8.2 订阅话题

| 话题 | 类型 | 默认值来源 | 说明 |
| --- | --- | --- | --- |
| `/image_combine_raw` | `sensor_msgs::msg::Image` | [launch/stereonet_model.launch.py](launch/stereonet_model.launch.py) | 双目左右目拼接图像。 |
| `/camera_right_info` | `sensor_msgs::msg::CameraInfo` | [launch/stereonet_model.launch.py](launch/stereonet_model.launch.py) | 右目相机信息，可用于更新内参和基线。 |
| `/camera/depth/image_rect_raw/compressedDepth` | `sensor_msgs::msg::CompressedImage` | 仅 `depth_compare=true` 时 | 外部深度图对比输入。 |
| `/camera/infra1/image_rect_raw/compressed` | `sensor_msgs::msg::CompressedImage` | 仅 `depth_compare=true` 时 | 外部左目/红外图像对比输入。 |

源码中 `stereo_image_topic` 未通过 launch 传入时的默认值为 `/stereo_image`，但主 launch 默认覆盖为 `/image_combine_raw`。

### 8.3 发布话题

默认节点名为 `StereoNetNode` 时，发布话题如下：

| 话题 | 类型 | 编码 / 内容 | 说明 |
| --- | --- | --- | --- |
| `/StereoNetNode/stereonet_pointcloud2` | `sensor_msgs::msg::PointCloud2` | XYZ/RGB 点云 | 根据深度图和相机内参生成点云，可选 PCL 过滤。 |
| `/StereoNetNode/stereonet_depth` | `sensor_msgs::msg::Image` | `mono16` | 深度图，像素值为深度，单位毫米。 |
| `/StereoNetNode/stereonet_visual` | `sensor_msgs::msg::Image` | `bgr8` | 上半部分为左目图，下半部分为视差/深度伪彩色可视化。 |
| `/StereoNetNode/rectified_image` | `sensor_msgs::msg::Image` | `nv12` 或 `bgr8` | 矫正后左目图。 |
| `/StereoNetNode/rectified_right_image` | `sensor_msgs::msg::Image` | `nv12` 或 `bgr8` | 矫正后右目图。 |
| `/StereoNetNode/compare_stereonet_visual` | `sensor_msgs::msg::Image` | `bgr8` | 外部深度结果对比图，仅 `depth_compare=true` 时发布。 |

## 9. 主要参数说明

参数主要在 [launch/stereonet_model.launch.py](launch/stereonet_model.launch.py) 中声明，并在 [src/stereonet_component.cpp](src/stereonet_component.cpp) 中读取。

### 9.1 输入与运行模式

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `stereo_image_topic` | `/image_combine_raw` | 双目拼接图像订阅话题。 |
| `camera_info_topic` | `/camera_right_info` | CameraInfo 订阅话题。 |
| `use_local_image` | `False` | 是否使用本地图片回灌推理。 |
| `local_image_path` | launch 中默认为包内 `config` 目录 | 本地图片目录。实际示例应传入 `data/` 目录。 |
| `image_format` | `png` | 本地图片后缀。 |
| `image_sleep` | `1` | 本地图片读入间隔，单位毫秒。 |
| `use_usb_camera` | `False` | USB camera 模式开关，但当前实现主体已注释。 |

### 9.2 双目图像与相机参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `stereo_combine_mode` | `1` | 拼接方式：`0` 表示左右拼接，`1` 表示上下拼接。 |
| `need_rectify` | `True` | 是否执行去畸变与极线矫正。 |
| `stereo_calib_file_path` | `config/stereo.yaml` | 双目标定文件路径。 |
| `camera_fx` | `527.1931` | 焦距 fx，未矫正或无需矫正时用于深度计算。 |
| `camera_fy` | `527.1931` | 焦距 fy。 |
| `camera_cx` | `659.710` | 主点 cx。 |
| `camera_cy` | `360.584` | 主点 cy。 |
| `base_line` | `0.119893` | 双目基线，单位米。 |
| `rectify_bgr` | `False` | 发布矫正图时是否发布 BGR。False 时发布 NV12 / mono 相关数据路径。 |

当 `need_rectify=true` 时，节点会优先从标定文件计算矫正后的内参与基线。若订阅到 `CameraInfo`，回调会更新 `camera_fx`、`camera_fy`、`camera_cx`、`camera_cy`、`base_line`。

### 9.3 模型与后处理参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `stereonet_model_file_path` | `config/x5baseplus_alldata_woIsaac.bin` | 模型文件路径。 |
| `postprocess` | `v2` | 后处理版本，可选 `v1`、`v2`、`v3`。 |
| `max_disp` | `192` | 最大视差范围。 |
| `uncertainty_th` | `-0.09` | `v3` 后处理相关阈值。 |

### 9.4 点云输出与过滤参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `need_pcl_filter` | `False` | 是否对点云执行 PCL 过滤。 |
| `height_min` | `0.03` | 点云高度下限，单位米。 |
| `height_max` | `5.0` | 点云高度上限，单位米。 |
| `leaf_size` | `0.05` | VoxelGrid 体素大小。 |
| `KMean` | `10` | StatisticalOutlierRemoval 临近点数量。 |
| `stdv` | `0.01` | StatisticalOutlierRemoval 标准差倍数阈值。 |
| `pc_max_depth` | `6.0` | 点云最大深度，单位米。 |

### 9.5 可视化参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `alpha` | `2` | 视差可视化线性缩放系数。 |
| `beta` | `0` | launch 中声明为 `beta`，但源码读取参数名为 `visual_beta`，存在命名不一致。 |
| `depth_type` | `point` | 可视化网格深度标注方式，`point` 为点值，`region` 为区域均值。 |
| `render_type` | `0` | `0` 固定视差缩放，`1` 视差自适应渲染，`2` 深度自适应渲染。 |
| `render_need_filter` | `True` | 渲染时是否进行过滤。 |
| `render_max_depth` | `10000` | 渲染最大深度，单位毫米。 |
| `depth_need_filter` | `True` | 深度图发布前是否过滤部分异常值。 |

### 9.6 保存与调试参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `save_image` | `False` | 是否保存输入图像。 |
| `save_image_all` | `False` | 是否保存更多中间/可视化图。 |
| `save_freq` | `1` | 保存频率。 |
| `save_image_to_nv12` | `False` | 是否保存 NV12 格式相关数据。 |
| `log_level` | `info` | ROS 日志等级。设置为 `debug` 可打印阶段耗时。 |

### 9.7 深度对比参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `depth_compare` | `False` | 是否开启外部深度图对比。 |
| `compare_depth_topic` | `/camera/depth/image_rect_raw/compressedDepth` | 外部压缩深度图。 |
| `compare_image_topic` | `/camera/infra1/image_rect_raw/compressed` | 外部图像。 |
| `visual_topic` | `/StereoNetNode/stereonet_visual` | 预留/历史可视化话题参数。 |

## 10. 配置文件与模型文件

### 10.1 双目标定文件

主标定文件：[config/stereo.yaml](config/stereo.yaml)

格式大致如下：

```yaml
%YAML:1.0
stereo0:
  cam0:
    camera_model: pinhole
    distortion_coeffs: [...]
    intrinsics: [fx, fy, cx, cy]
    resolution: [width, height]
  cam1:
    T_cn_cnm1:
      - [r00, r01, r02, tx]
      - [r10, r11, r12, ty]
      - [r20, r21, r22, tz]
      - [0.0, 0.0, 0.0, 1.0]
    camera_model: pinhole
    distortion_coeffs: [...]
    intrinsics: [fx, fy, cx, cy]
    resolution: [width, height]
```

`StereoRectify` 会读取 `stereo0`、`cam0`、`cam1`。如需使用多组相机，请确认 `camera_config_parse()` 如何遍历 YAML 中的 stereo 配置。

### 10.2 模型文件

[config/](config/) 中包含多个模型/二进制文件：

| 文件 | 说明 |
| --- | --- |
| [config/x5baseplus_alldata_woIsaac.bin](config/x5baseplus_alldata_woIsaac.bin) | 主 launch 默认模型。 |
| [config/x5baseplus_alldata_woIsaac_yuv444.bin](config/x5baseplus_alldata_woIsaac_yuv444.bin) | 另一版 X5 模型。 |
| [config/model.hbm](config/model.hbm) | component launch 默认模型。 |
| [config/ds2.hbm](config/ds2.hbm) | HBM 模型文件。 |
| [config/DStereoV2.1.bin](config/DStereoV2.1.bin) | 另一版 Stereo 模型。 |
| [config/stereo.bin](config/stereo.bin) | 当前工作区未跟踪模型/二进制文件。 |

不同模型的输入 tensor 类型、输入分辨率、输出分辨率可能不同，节点启动后会通过 hbDNN 查询模型输入/输出尺寸，并据此 resize 或校验图像。

## 11. Launch 文件说明

### 11.1 主模型 launch

文件：[launch/stereonet_model.launch.py](launch/stereonet_model.launch.py)

作用：启动 `stereonet_model_node`。

默认行为：

- 使用 `stereo_image_topic=/image_combine_raw`。
- 使用 `camera_info_topic=/camera_right_info`。
- 默认 `need_rectify=True`。
- 默认模型为 `x5baseplus_alldata_woIsaac.bin`。
- 默认标定文件为 `stereo.yaml`。
- 默认节点名为 `StereoNetNode`。
- 启动时执行 `echo 1 > /sys/devices/system/cpu/cpufreq/boost` 以打开 CPU boost。

示例：

```bash
source /opt/tros/humble/setup.bash

ros2 launch hobot_stereonet stereonet_model.launch.py \
  stereo_image_topic:=/image_combine_raw \
  stereo_combine_mode:=1 \
  need_rectify:=True \
  log_level:=debug
```

如果按当前源码包名启动，可能需要：

```bash
ros2 launch hobot_stereonet_new stereonet_model.launch.py ...
```

但该 launch 内部 `get_package_share_directory('hobot_stereonet')` 仍会查找 `hobot_stereonet`，因此源码包名和 launch 内包名需要统一后才能稳定使用源码安装版本。

### 11.2 Web 可视化 launch

文件：[launch/stereonet_model_web_visual.launch.py](launch/stereonet_model_web_visual.launch.py)

作用：组合启动：

1. MIPI 双目相机节点 `mipi_cam_dual_channel.launch.py`。
2. StereoNet 主模型节点。
3. `hobot_codec` JPEG 编码节点。
4. `websocket` 图像展示节点。

数据流：

```text
mipi_cam
  → /image_combine_raw
  → StereoNetNode
  → /StereoNetNode/stereonet_visual
  → hobot_codec
  → /image_jpeg
  → websocket
  → 浏览器访问 RDK_IP:8000
```

示例：

```bash
source /opt/tros/humble/setup.bash

ros2 launch hobot_stereonet stereonet_model_web_visual.launch.py \
  stereo_image_topic:=/image_combine_raw \
  stereo_combine_mode:=1 \
  need_rectify:=True \
  height_min:=0.1 \
  height_max:=1.0 \
  KMean:=10 \
  stdv:=0.01 \
  leaf_size:=0.05
```

浏览器访问：

```text
http://<RDK_X5_IP>:8000
```

### 11.3 离线推理 launch

文件：[launch/stereonet_offline_infer.launch.py](launch/stereonet_offline_infer.launch.py)

作用：

- 启动 `hobot_shm`。
- 以 `use_local_image=true`、`need_rectify=false` 启动 StereoNet。
- 启动 JPEG 编码与 websocket 展示。

示例：

```bash
source /opt/tros/humble/setup.bash
cd /opt/tros/humble/share/hobot_stereonet

ros2 launch hobot_stereonet stereonet_offline_infer.launch.py \
  local_image_path:=$(pwd)/data \
  camera_fx:=505.044342 \
  camera_fy:=505.044342 \
  camera_cx:=605.167053 \
  camera_cy:=378.247009 \
  base_line:=0.069046
```

如果本地图片已经完成去畸变与极线对齐，应设置：

```bash
need_rectify:=False
```

### 11.4 Component launch

文件：[launch/stereonet_model_component.launch.py](launch/stereonet_model_component.launch.py)

作用：通过 `rclcpp_components/component_container` 加载：

- `stereonet::StereoNetNode`
- `stereonet::StereoNetSubNode`

适用于测试 ROS 2 组件内通信或组合部署。该 launch 默认模型为 `model.hbm`，与主模型 launch 默认的 `.bin` 文件不同，使用前需确认模型与平台匹配。

### 11.5 其他相机/对比 launch

[launch/](launch/) 下还有多个变体：

- `stereonet_model_web_visual_v1.launch.py`
- `stereonet_model_web_visual_v2.launch.py`
- `stereonet_model_web_visual_v3.launch.py`
- `stereonet_model_web_visual_cmp_rs_*.launch.py`
- `stereonet_model_web_visual_zed_*.launch.py`

这些 launch 面向不同相机或对比场景，例如 Realsense、ZED、mini 相机等。使用前应检查其中：

- 输入图像话题。
- 标定文件路径。
- 模型路径。
- 是否启用 `depth_compare`。
- codec 输入话题。
- 图像拼接方式。

## 12. 安装与编译

### 12.1 通过 Debian 包安装

README 推荐在 RDK 上使用：

```bash
sudo apt update
sudo apt-get remove tros-humble-stereonet-model
# 如果卸载失败：
# sudo dpkg --remove --force-all tros-humble-stereonet-model

sudo apt install -y tros-humble-hobot-stereonet
```

安装后环境：

```bash
source /opt/tros/humble/setup.bash
```

### 12.2 从源码编译

在 ROS 2 workspace 中放置本包后：

```bash
source /opt/tros/humble/setup.bash
colcon build --packages-select hobot_stereonet_new
source install/setup.bash
```

若需要按历史包名 `hobot_stereonet` 使用 launch，需要统一以下位置：

- [package.xml](package.xml) 的 `<name>`。
- [CMakeLists.txt](CMakeLists.txt) 的 `project(...)`。
- [launch/stereonet_model.launch.py](launch/stereonet_model.launch.py) 中 `get_package_share_directory(...)`。
- 其他 launch 文件中的 `get_package_share_directory(...)`。
- launch 中 `Node(package=...)`。

## 13. 使用示例

### 13.1 在线双目相机 + Web 显示

```bash
source /opt/tros/humble/setup.bash

ros2 launch hobot_stereonet stereonet_model_web_visual.launch.py \
  stereo_image_topic:=/image_combine_raw \
  stereo_combine_mode:=1 \
  need_rectify:=True \
  height_min:=0.1 \
  height_max:=1.0 \
  KMean:=10 \
  stdv:=0.01 \
  leaf_size:=0.05
```

然后在同一网络下的电脑浏览器访问：

```text
http://<RDK_X5_IP>:8000
```

### 13.2 仅启动模型节点

```bash
source /opt/tros/humble/setup.bash

ros2 launch hobot_stereonet stereonet_model.launch.py \
  stereo_image_topic:=/image_combine_raw \
  stereo_combine_mode:=1 \
  need_rectify:=True \
  log_level:=info
```

另开终端检查话题：

```bash
ros2 topic list | grep StereoNetNode
ros2 topic echo /StereoNetNode/stereonet_depth --once
```

### 13.3 本地图片回灌

本地目录需要包含：

```text
left000000.png
right000000.png
left000001.png
right000001.png
...
```

命令：

```bash
source /opt/tros/humble/setup.bash
cd /opt/tros/humble/share/hobot_stereonet

ros2 launch hobot_stereonet stereonet_model_web_visual.launch.py \
  need_rectify:=False \
  use_local_image:=True \
  local_image_path:=$(pwd)/data \
  camera_fx:=505.044342 \
  camera_fy:=505.044342 \
  camera_cx:=605.167053 \
  camera_cy:=378.247009 \
  base_line:=0.069046
```

### 13.4 开启 debug 耗时日志

```bash
ros2 launch hobot_stereonet stereonet_model.launch.py \
  stereo_image_topic:=/image_combine_raw \
  stereo_combine_mode:=1 \
  need_rectify:=True \
  log_level:=debug
```

debug 日志会包含类似阶段耗时：

- `nv12->bgr`
- `stereo_rectify`
- `bgr_to_nv12`
- `hbDNNWaitTaskDone`
- `postprocess`
- `convert to depth`
- `pub_visual`
- `pub_depth_image`
- `pub_pointcloud2`
- `pub_rectified`

## 14. 可视化输出说明

### 14.1 深度图

话题：`/StereoNetNode/stereonet_depth`

- 类型：`sensor_msgs::msg::Image`
- 编码：`mono16`
- 单位：毫米
- 无效值：0

可用于：

- RViz2 Image 显示。
- Python/OpenCV 读取后做测距。
- 后续障碍物感知或三维重建。

### 14.2 伪彩色图

话题：`/StereoNetNode/stereonet_visual`

- 类型：`sensor_msgs::msg::Image`
- 编码：`bgr8`
- 图像上半部分：左目原图/矫正图。
- 图像下半部分：视差或深度渲染结果。

该话题常被 `hobot_codec` 编码成 JPEG，然后通过 websocket 在浏览器显示。

### 14.3 点云

话题：`/StereoNetNode/stereonet_pointcloud2`

- 类型：`sensor_msgs::msg::PointCloud2`
- 坐标由深度和内参反投影得到。
- 可配置高度范围和最大深度过滤。
- 可选执行 PCL 体素和离群点过滤。

RViz2 中可添加 PointCloud2 显示该话题。

## 15. 离线工具

### 15.1 基线对齐检查工具

路径：[tools/stereonet_matcher.cpp](tools/stereonet_matcher.cpp)

功能：

- 读取左右目图片。
- 使用 ORB 特征提取和 BFMatcher 匹配。
- 选取较优匹配点。
- 比较左右目匹配点 y 坐标差异。
- 绿色表示 y 坐标对齐较好，红色表示存在明显偏差。
- 保存结果图 `result.jpg`。

编译：

```bash
cd tools
mkdir build
cd build
cmake ..
make -j2
```

运行：

```bash
./stereonet_matcher --ros-args -p image_path:=/path/to/images
```

期望图片目录格式通常为：

```text
images/
├── cam0/data/*.png
└── cam1/data/*.png
```

### 15.2 深度图/视差图渲染工具

路径：[script/render.py](script/render.py)

功能：

- 支持渲染深度图和视差图。
- 深度图要求 `uint16` 单通道 PNG。
- 视差图要求 `float32` 单通道 PFM/TIFF。
- 支持 speckle filter。
- 支持叠加左图。
- 支持批量保存和 GIF 输出。

批量渲染：

```bash
python script/render.py \
  --img_dir=./depth_img_dir \
  --img_type=depth \
  --save_dir=./render_depth
```

单张渲染：

```bash
python script/render.py \
  --img_path=./depth000001.png \
  --img_type=depth \
  --save_dir=./render_depth
```

常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--img_dir` | 空 | 批量图片目录。 |
| `--img_path` | 空 | 单张图片路径。 |
| `--img_type` | `depth` | `depth` 或 `disp`。 |
| `--min_disp` | `2.0` | 视差最小有效值。 |
| `--max_disp` | `192.0` | 视差最大有效值。 |
| `--min_depth` | `0.0` | 深度最小有效值。 |
| `--max_depth` | `10000.0` | 深度最大有效值，单位毫米。 |
| `--save_dir` | 空 | 保存目录。 |
| `--save_gif` | `False` | 是否保存 GIF。 |
| `--need_left_img` | `False` | 是否叠加左图。 |
| `--need_speckle_filter` | `True` | 是否执行散点过滤。 |

### 15.3 深度查看脚本

路径：[script/evaluate_depth.py](script/evaluate_depth.py)

功能：

- 订阅 `/StereoNetNode/stereonet_depth`。
- 订阅 `/StereoNetNode/rectified_image`。
- 显示 RGB/灰度图与深度伪彩色图。
- 支持鼠标点击查看对应位置深度。

适合快速检查模型输出深度值是否合理。

## 16. 数据采集

`data_collection` 节点适用于采集矫正后的双目图像和 IMU 数据。

启动前确保 StereoNetNode 正在发布：

- `/StereoNetNode/rectified_image`
- `/StereoNetNode/rectified_right_image`

运行示例：

```bash
ros2 run hobot_stereonet_new data_collection \
  --ros-args \
  -p image0_topic:=/StereoNetNode/rectified_image \
  -p image1_topic:=/StereoNetNode/rectified_right_image \
  -p imu_topic:=/imu_data
```

输出：

```text
storage/cam0/data/<timestamp>.png
storage/cam1/data/<timestamp>.png
storage/imu0/data.csv
```

## 17. 二次开发指南

### 17.1 更换模型

更换模型时需要确认：

1. 模型文件可被 `hbDNNInitializeFromFiles` 正确加载。
2. 模型输入格式是否为 NV12 或 NV12_SEPARATE。
3. 模型输入尺寸是否与相机输出一致。
4. 模型输出 tensor 数量和 layout 是否与当前 `postprocess_v1/v2/v3` 匹配。
5. `max_disp` 是否与模型训练配置一致。
6. 输出视差维度是否与 `get_model_output_size()` 读取结果一致。

启动时通过参数指定：

```bash
stereonet_model_file_path:=/path/to/model.bin
postprocess:=v2
max_disp:=192
```

### 17.2 更换相机

需要准备：

1. 左右目图像发布节点。
2. 拼接后的 `sensor_msgs/Image`，或修改代码支持分别订阅左右目。
3. 正确的 `stereo_combine_mode`。
4. 标定 YAML 文件。
5. 相机分辨率与模型输入尺寸的匹配策略。

若相机输出未矫正图，设置：

```bash
need_rectify:=True
stereo_calib_file_path:=/path/to/stereo.yaml
```

若相机输出已经完成去畸变和极线对齐，设置：

```bash
need_rectify:=False
camera_fx:=...
camera_fy:=...
camera_cx:=...
camera_cy:=...
base_line:=...
```

### 17.3 支持分别订阅左右目图像

当前主流程订阅的是拼接后的单张图像。如果需要支持左右目分别订阅，可考虑：

1. 使用 `message_filters` 同步左右目 `sensor_msgs/Image`。
2. 新增参数：`left_image_topic`、`right_image_topic`。
3. 在同步回调中构造 `inference_data_t` 并放入 `inference_que_`。
4. 保留当前拼接图订阅作为兼容模式。

### 17.4 调整点云坐标系

点云坐标由深度图和相机内参反投影得到。若下游坐标系要求不同，需要检查 [src/stereonet_component.cpp](src/stereonet_component.cpp) 中点云生成逻辑，并确认：

- `frame_id` 是否正确。
- x/y/z 方向是否符合 ROS 坐标规范。
- 深度单位是否从毫米正确转换为米。
- 高度过滤 `height_min`、`height_max` 对应的是哪个坐标轴。

### 17.5 性能优化方向

可以从以下方向优化：

- 减少 BGR 与 NV12 的重复转换。
- 上游直接提供模型需要的 NV12 尺寸和格式。
- 降低发布频率或按订阅者数量跳过部分输出。
- 关闭不需要的点云发布或 PCL 过滤。
- 关闭 `save_image_all` 等磁盘写入。
- 使用 `log_level:=debug` 定位耗时阶段。
- 根据模型输入分辨率调整相机输出，避免频繁 resize。

## 18. 常见问题与排查

### 18.1 launch 找不到包

现象：

```text
PackageNotFoundError: "package 'hobot_stereonet' not found"
```

可能原因：

- 当前源码包名是 `hobot_stereonet_new`，但 launch 内部查找 `hobot_stereonet`。
- 环境没有 source 正确的 `setup.bash`。
- 使用 Debian 包名和源码包名混淆。

处理：

1. 确认 `source /opt/tros/humble/setup.bash` 或 `source install/setup.bash`。
2. 使用 `ros2 pkg list | grep stereonet` 检查实际包名。
3. 统一 package.xml、CMakeLists.txt 和 launch 中的包名。

### 18.2 模型加载失败

可能原因：

- `stereonet_model_file_path` 路径错误。
- 模型文件不适配当前平台。
- 缺少 Horizon DNN 运行时库。
- 交叉编译/运行环境库路径不正确。

排查：

```bash
ls -lh /path/to/model.bin
ldd install/hobot_stereonet_new/lib/hobot_stereonet_new/stereonet_model_node
```

并观察 `hbDNNInitializeFromFiles failed` 等日志。

### 18.3 输入图像尺寸不匹配

对于 BGR 输入，源码会 resize 到模型输入尺寸。对于 NV12 输入，源码要求图像尺寸必须与模型输入尺寸严格匹配，否则会 fatal。

注意 README 中提到模型输入尺寸为宽 640、高 352。实际当前模型尺寸以 hbDNN 查询结果为准。

### 18.4 NV12 拼接方式问题

README 中明确说明：如果双目相机发布图像格式为 NV12，那么双目图像拼接方式必须为上下拼接。

因此通常设置：

```bash
stereo_combine_mode:=1
```

### 18.5 深度值明显不准

优先检查：

1. 左右目是否极线对齐。
2. `stereo_combine_mode` 是否正确。
3. 左右目顺序是否正确。
4. `camera_fx` 和 `base_line` 是否正确。
5. `need_rectify` 是否与输入图像状态匹配。
6. 模型输入图像是否被异常 resize。
7. 使用 [tools/stereonet_matcher.cpp](tools/stereonet_matcher.cpp) 检查基线对齐。

### 18.6 没有可视化输出

检查：

```bash
ros2 topic list | grep stereonet_visual
ros2 topic info /StereoNetNode/stereonet_visual
```

注意 `pub_visual_image()` 中如果没有订阅者且 `save_image_all=false`，会直接跳过可视化图发布构造逻辑。因此要看到持续输出，需要有订阅者，例如 codec、RViz2 或 `ros2 topic echo/hz`。

### 18.7 点云为空或很少

检查：

- 深度图是否有效。
- `pc_max_depth` 是否过小。
- `height_min` / `height_max` 是否过滤过严。
- `need_pcl_filter` 是否开启且 `leaf_size` 太大。
- `KMean` 和 `stdv` 是否过于激进。

### 18.8 本地图片无法读取

要求文件名严格类似：

```text
left000000.png
right000000.png
left000001.png
right000001.png
```

并且 `image_format` 与后缀一致。路径建议不要依赖默认值，显式传入：

```bash
local_image_path:=/absolute/path/to/data
image_format:=png
```

## 19. 已知注意事项

### 19.1 包名不一致

当前源码存在包名不一致：

- [package.xml](package.xml) 中包名为 `hobot_stereonet_new`。
- [CMakeLists.txt](CMakeLists.txt) 中 project 为 `hobot_stereonet_new`。
- 多个 launch 文件使用 `get_package_share_directory('hobot_stereonet')`。
- README 中命令使用 `hobot_stereonet`。
- 主 launch 中 `Node(package='hobot_stereonet_new')`。

这会导致源码安装后某些 launch 查找 share 目录失败。建议统一为一个包名。

### 19.2 `beta` 与 `visual_beta` 参数名不一致

[launch/stereonet_model.launch.py](launch/stereonet_model.launch.py) 声明参数名为 `beta`，但 [src/stereonet_component.cpp](src/stereonet_component.cpp) 中读取的是 `visual_beta`。因此通过 launch 传 `beta:=...` 可能不会影响源码中的 `visual_beta_`。

建议统一参数名，或在源码中兼容 `beta`。

### 19.3 `local_image_path` 默认值不适合本地图片示例

主 launch 默认 `local_image_path` 指向包内 `config` 目录，但 README 示例和实际图片在 `data/` 目录。使用本地图片推理时建议显式传参。

### 19.4 CPU boost 命令需要权限

主 launch 会执行：

```bash
echo 1 > /sys/devices/system/cpu/cpufreq/boost
```

该操作可能需要 root 权限，或在某些系统上路径不存在。失败通常不影响节点逻辑，但会影响性能设置。

### 19.5 主流程只订阅拼接图

当前主流程不是分别订阅左右目，而是订阅已经拼接好的双目图像。若上游相机节点输出左右目独立话题，需要改造订阅同步逻辑或增加拼接节点。

## 20. 推荐调试流程

首次部署建议按以下顺序验证：

1. 确认包和 launch 可找到：

   ```bash
   ros2 pkg list | grep stereonet
   ```

2. 确认模型文件存在：

   ```bash
   ls -lh /opt/tros/humble/share/hobot_stereonet/config/
   ```

3. 启动相机，确认输入图像：

   ```bash
   ros2 topic info /image_combine_raw
   ros2 topic hz /image_combine_raw
   ```

4. 启动模型节点 debug 日志：

   ```bash
   ros2 launch hobot_stereonet stereonet_model.launch.py log_level:=debug
   ```

5. 确认输出话题：

   ```bash
   ros2 topic list | grep StereoNetNode
   ros2 topic hz /StereoNetNode/stereonet_visual
   ros2 topic hz /StereoNetNode/stereonet_depth
   ```

6. 在 RViz2 或 Web 端查看结果。

7. 如果深度不准，先检查左右目基线对齐，再检查内参和 baseline。

## 21. 关键源码入口速查

| 需求 | 入口 |
| --- | --- |
| 看主节点类定义 | [include/stereonet_component.h](include/stereonet_component.h) |
| 看主节点实现 | [src/stereonet_component.cpp](src/stereonet_component.cpp) |
| 看可执行入口 | [src/node.cpp](src/node.cpp) |
| 看模型加载与推理 | [src/stereonet_process.cpp](src/stereonet_process.cpp) |
| 看 DNN 封装接口 | [include/stereonet_process.h](include/stereonet_process.h) |
| 看双目矫正 | [include/stereo_rectify.h](include/stereo_rectify.h) |
| 看图像格式转换 | [src/image_conversion.cpp](src/image_conversion.cpp) |
| 看点云过滤 | [include/pcl_filter.h](include/pcl_filter.h) |
| 看数据采集 | [src/data_collection.cpp](src/data_collection.cpp) |
| 看主 launch | [launch/stereonet_model.launch.py](launch/stereonet_model.launch.py) |
| 看 Web launch | [launch/stereonet_model_web_visual.launch.py](launch/stereonet_model_web_visual.launch.py) |
| 看离线推理 launch | [launch/stereonet_offline_infer.launch.py](launch/stereonet_offline_infer.launch.py) |
| 看渲染脚本 | [script/render.py](script/render.py) |
| 看基线检查工具 | [tools/stereonet_matcher.cpp](tools/stereonet_matcher.cpp) |

## 22. 总结

该项目是一个面向 RDK X5 / TogetheROS Humble 的完整双目深度估计示例，核心能力包括：

- 双目拼接图输入。
- 可选双目去畸变与极线矫正。
- Horizon BPU 上运行 StereoNet 模型。
- 输出视差、深度、可视化图和点云。
- 支持 Web 可视化、RViz2 查看和本地图片离线回灌。
- 提供基线对齐检查、深度渲染、数据采集等辅助工具。

二次开发时最需要关注三点：

1. 模型输入/输出与后处理是否匹配。
2. 相机标定、左右目顺序和拼接方式是否正确。
3. 当前源码包名与 launch/README 中历史包名存在不一致，需要在实际部署前统一。