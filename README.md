# RM 视觉考核：装甲板自瞄感知链路

ROS 1 Noetic + OpenCV 4.2（C++14）实现的装甲板检测、PnP 位姿、TF、单目标跟踪与提前量预测。

> 本仓库是考核提交主体。`lib&docs/` 是本地素材目录（bag、PDF、onnx），已在 `.gitignore` 中忽略，不随仓库提交。

---

## 1. 完成内容

| 考核项 | 实现 | 位置 |
| --- | --- | --- |
| 图像接入 + camera_info | compressed 图像解码、缓存 K/D/frame_id、原 header 转发 | `src/ft_detector` |
| 红/蓝 + 大/小装甲板识别 | HSV 双段红、轮廓、灯条配对、大小板分类、多目标去重 | `src/ft_detector/src/armor_detector.cpp` |
| 动态调参 | 红蓝 HSV、最小面积、长宽比、填充率、配对阈值、反光抑制 | `src/ft_detector/cfg/ArmorDetector.cfg` |
| PnP + TF | 灯条四端点定义、`solvePnP(IPPE)`、重投影校验、`camera -> armor_<id>` | `src/ft_detector/src/pnp_solver.cpp` |
| `/ft/detection` | 每帧发布，空帧也发，header 沿用图像时间戳 | `src/ft_detector/src/detector_node.cpp` |
| 调试图 | `/ft/debug/image` 画框、ID、大小、顶点、XYZ 坐标轴 | `src/ft_detector/src/detector_node.cpp` |
| 单目标跟踪 | Alpha-Beta 滤波、锁定、0.5 s 丢失删除、0.1 s 提前量 | `src/ft_tracker` |
| RViz 可视化 | TF 坐标轴、当前/预测 Marker、debug 图像 | `src/ft_bringup/rviz/demo.rviz` |
| 一键启动 | detector + tracker + RViz，可选 rosbag 播放 | `src/ft_bringup/launch/demo.launch` |

---

## 2. 环境与依赖

- Ubuntu 20.04 + ROS Noetic + OpenCV 4.2
- `roscpp`、`sensor_msgs`、`std_msgs`、`geometry_msgs`、`visualization_msgs`
- `image_transport` + `compressed_image_transport`
- `cv_bridge`、`tf2`、`tf2_ros`、`dynamic_reconfigure`
- `rviz`、`rqt_image_view`、`rqt_reconfigure`、`rosbag`

Ubuntu 下安装：

```bash
sudo apt install \
  ros-noetic-cv-bridge ros-noetic-image-transport \
  ros-noetic-image-transport-plugins ros-noetic-compressed-image-transport \
  ros-noetic-tf2 ros-noetic-tf2-ros ros-noetic-dynamic-reconfigure \
  ros-noetic-rviz ros-noetic-rqt-image-view ros-noetic-rqt-reconfigure \
  ros-noetic-rosbag
```

编译：

```bash
source /opt/ros/noetic/setup.bash
cd ~/vision_final_test
catkin_make -DCMAKE_EXPORT_COMPILE_COMMANDS=1
source devel/setup.bash
```

> 如果 `catkin_make` 后运行的还是旧二进制，先删掉生成的 `build/`、`devel/` 重新编译；这两个目录本来就不进 Git。

---

## 3. 仓库结构

```text
vision_final_test/
├── README.md
├── ai_usage.md
├── src/
│   ├── ft_detection/       # 官方消息包：DetectionFrame / Detection
│   ├── ft_detector/        # 图像接入 + HSV 识别 + PnP + TF + debug
│   │   ├── cfg/ArmorDetector.cfg
│   │   ├── include/ft_detector/armor_detector.h
│   │   ├── include/ft_detector/pnp_solver.h
│   │   └── src/{detector_node,armor_detector,pnp_solver}.cpp
│   ├── ft_tracker/         # Alpha-Beta 跟踪 + /ft/track + Marker
│   └── ft_bringup/         # launch + YAML + RViz
│       ├── config/detector.yaml
│       ├── config/tracker.yaml
│       ├── launch/detector.launch
│       ├── launch/tracker.launch
│       ├── launch/demo.launch
│       └── rviz/demo.rviz
├── docs/                   # 数据流、调试记录、参数、验收清单、答辩准备
└── bonus/                  # 反光抑制与 badcase 分析
```

---

## 4. 数据流

```text
/hk_camera/image_raw/compressed  (JPEG, header: stamp + frame_id)
        │  image_transport compressed 插件解压
        ▼
sensor_msgs/Image ──cv_bridge::toCvShare──> cv::Mat (BGR)
        │
        ▼
ArmorDetector：HSV → 轮廓 → 灯条 → 配对 → 2D 候选板
        │
        ▼
PnPSolver：solvePnP(IPPE) → rvec/tvec → 四元数 + 重投影误差
        │
        ├──> /ft/detection   ft_detection/DetectionFrame
        ├──> /tf             camera_frame -> armor_<id>
        └──> /ft/debug/image 画框/ID/大小/顶点/XYZ 轴

/ft/detection
        │
        ▼
AlphaBetaTracker：选目标 → 关联 → 滤波 → 预测
        │
        ├──> /ft/track          ft_tracker/Track
        └──> /ft/debug/marker   visualization_msgs/Marker
```

`camera_info` 与图像是两个独立话题：节点缓存最新一份 `CameraInfo`，PnP 时取 `K`、`D` 和 `header.frame_id`。不同 bag 的 frame_id 可能是 `camera_optical_frame` 或 `hk_camera_ca`，所以代码里没有写死。

---

## 5. 快速开始

### 5.1 一键启动（推荐）

终端 1：

```bash
source /opt/ros/noetic/setup.bash
source ~/vision_final_test/devel/setup.bash
roslaunch ft_bringup demo.launch
```

终端 2：

```bash
source /opt/ros/noetic/setup.bash
source ~/vision_final_test/devel/setup.bash
rosbag play --clock -l "$HOME/visionfinal2/OriginalBags/red_4.bag"
```

> 如果素材放在本仓库的 `lib&docs/` 下，路径里有 `&`，整条路径要加引号：
> `rosbag play --clock -l "$HOME/vision_final_test/lib&docs/视觉最终考核文件库/OriginalBags/red_4.bag"`

`demo.launch` 也可以顺便播放 bag（路径简单时）：

```bash
roslaunch ft_bringup demo.launch play_bag:=true \
  bag:=$HOME/visionfinal2/OriginalBags/red_4.bag
```

### 5.2 分开启动（调试用）

```bash
roslaunch ft_bringup detector.launch
roslaunch ft_bringup tracker.launch
```

只测跟踪、不跑检测（用官方带检测的 bag）：

```bash
roslaunch ft_bringup tracker.launch
rosbag play --clock -l "$HOME/visionfinal2/OriginalBags/red_4_with_detection.bag"
```

### 5.3 看调试图和调参

```bash
rosrun rqt_image_view rqt_image_view /ft/debug/image
rosrun rqt_reconfigure rqt_reconfigure
```

`rqt_reconfigure` 里选 `/ft_detector`，拖动 HSV、最小面积、配对阈值会实时生效；拖动 `red_v_min` 到 250 可以直接看到红板检测消失，拖回 100 恢复。

### 5.4 看话题

```bash
rostopic echo /ft/detection
rostopic echo /ft/track

# 只输出轨迹关键字段
rostopic echo -p /ft/track | head
```

RViz 默认 fixed frame 是 `hk_camera_ca`（`red_4.bag`）。如果换用 `blue_1` / `blue_guard` / `red_1&3`，在 RViz 左上角把 Fixed Frame 改成 `camera_optical_frame`。也可以使用：

```bash
roslaunch ft_bringup demo.launch rviz_config:=$(find ft_bringup)/rviz/demo_camera.rviz
```

---

## 6. 算法与坐标约定

### 6.1 装甲板四顶点（定义一）

整个链路固定使用**一对灯条的四个端点**，顺序为：

```text
0: 左上 TL
1: 右上 TR
2: 右下 BR
3: 左下 BL
```

PnP 物体点顺序与之一一对应：

```text
(-W/2, -L/2, 0)  (W/2, -L/2, 0)  (W/2, L/2, 0)  (-W/2, L/2, 0)
```

物理尺寸（YAML，单位 mm）：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `large_width_mm` | 235 | 大板灯条中心距 |
| `small_width_mm` | 120 | 小板灯条中心距 |
| `large_bar_length_mm` | 55 | 大板灯条长度 |
| `small_bar_length_mm` | 55 | 小板灯条长度 |

> 灯条长度 55 mm 是按提供数据反推并验证的；如果换一批实物装甲板，应在 [03_参数说明与调参记录.md](docs/03_参数说明与调参记录.md) 中记录实测值并同步 YAML。

### 6.2 坐标系

- 相机光学系：x 右、y 下、z 前（右手系）。
- 装甲板系：x 沿灯条中心连线向右、y 沿灯条向下、z 垂直板面向外（右手系）。
- TF：`camera_info.header.frame_id -> armor_<id>`，四元数由 `rvec` 转旋转矩阵再转四元数。
- `pose.position = tvec`，单位米；`pose.orientation` 为上述装甲板系姿态。

### 6.3 大小板分类

用灯条中心距与灯条平均长度之比：

```text
gap_ratio = gap / avg(bar_length)
is_large = gap_ratio > large_gap_ratio   (默认 2.90)
```

正对时大板约 4.3、小板约 2.2；斜看大板会缩小，存在与小板重叠的模糊区间，README 和 [03_参数说明与调参记录.md](docs/03_参数说明与调参记录.md) 都记录了这个限制。

### 6.4 跟踪

状态 `[x,y,z,vx,vy,vz]`，观测 `[x,y,z]`：

```text
预测：p = p + v * dt
修正：r = z - p
      p = p + alpha * r
      v = v + beta  * r / dt
```

默认 `alpha=0.5`、`beta=0.1`、关联门限 0.5 m、丢失 0.5 s 删除、提前量 `T=0.1 s`。所有 `dt` 来自两帧 `/ft/detection` 的 `header.stamp`，不使用 `ros::Time::now()`。

---

## 7. 话题、消息、参数

### 7.1 话题

| 话题 | 类型 | 方向 |
| --- | --- | --- |
| `/hk_camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | bag → detector |
| `/hk_camera/camera_info` | `sensor_msgs/CameraInfo` | bag → detector |
| `/ft/detection` | `ft_detection/DetectionFrame` | detector → tracker/调试 |
| `/ft/track` | `ft_tracker/Track` | tracker → 调试 |
| `/ft/debug/image` | `sensor_msgs/Image` | detector → rqt |
| `/ft/debug/marker` | `visualization_msgs/Marker` | tracker → RViz |
| `/tf` | `tf2_msgs/TFMessage` | detector → RViz |

`/ft/detection` 每帧都发，没有目标时 `detections` 为空；这样 tracker 能持续拿到图像时间戳计算 `dt`。

### 7.2 参数

- 检测：`src/ft_bringup/config/detector.yaml`
- 跟踪：`src/ft_bringup/config/tracker.yaml`
- 动态参数：`src/ft_detector/cfg/ArmorDetector.cfg`
- `launch` 全部使用 `$(find ft_bringup)`，没有写死绝对路径。

---

## 8. 验证结果（本机）

| 项目 | 结果 |
| --- | --- |
| `catkin_make` | 通过 |
| `/ft/debug/image` | ~13–15 Hz（限频），1440×1080 |
| header 时间戳 | 与输入图像一致，例如 `stamp=1792940256.733`、`frame=hk_camera_ca` |
| 红/蓝识别 | 四个 bag 均能出框；红 H 用两段区间 |
| 动态调参 | `red_v_min: 100 → 250` 时 `/ft/debug/image` 从 `detections=1` 变 `detections=0` |
| PnP（red_4 小板） | 本节点 `t=(-0.247,-0.218,3.712)`，参考包 `t=(-0.249,-0.219,3.718)` |
| PnP（blue_1 大板） | 本节点 `z=2.965 m`，参考包 `z=3.026 m` |
| TF | `hk_camera_ca -> armor_0`，时间戳与图像一致 |
| 跟踪 | `/ft/track` ~23 Hz，轨迹 ID 稳定；纯预测帧 `tracking=false` |
| 一键 launch | detector + tracker + RViz（`rviz:=false` 下也已验证节点/话题） |

详细记录见 [02_调试与验证记录.md](docs/02_调试与验证记录.md)。

---

## 9. 已知问题与限制

1. **大小板斜视模糊**：`gap_ratio` 在斜看大板时会接近小板正对值，2.9 的阈值不能 100% 区分；这是传统几何方法的固有限制，详见 [03_参数说明与调参记录.md](docs/03_参数说明与调参记录.md) 和 [bonus/badcase_analysis.md](bonus/badcase_analysis.md)。
2. **地面反光**：亮灯条会在光滑地面形成倒影，已加“下方候选与上方候选水平对齐 + 宽度接近 + 竖直距离足够大”的抑制规则；极端场景仍可能误判。
3. **帧率**：1440×1080 上每帧都做 HSV + 轮廓，实测 `/ft/detection` 约 20–25 Hz；调试图限频 15 Hz。若需要更高帧率，可后续加 ROI 或多线程。
4. **灯条长度**：PnP 用 55 mm 灯条长度；不同批实物若不同，需要实测并改 YAML。
5. **RViz fixed frame**：`demo.rviz` 默认 `hk_camera_ca`，换 bag 时改为 `camera_optical_frame`，或使用 `demo_camera.rviz`。
6. **`ft_detection.confidence`**：传统几何方法没有概率输出，填 `1.0` 占位；不要把它当真实置信度。
7. **ONNX 进阶**：`armor.onnx` 为 FP16，OpenCV 4.2 DNN 直接加载报 `Unsupported data type: FLOAT16`；转 FP32 后能 load 但 forward 在 Concat 形状推断失败。ONNX Runtime Python 可跑通样例，但当前环境没有 C++ 头文件/独立库，未接入主链路；尝试记录见 [bonus/nn_attempt.md](bonus/nn_attempt.md)。

---

## 10. 开发过程与提交

分阶段提交（与 Git 历史对应）：

| 阶段 | 内容 | commit |
| --- | --- | --- |
| Phase 0 | 工作空间、`.gitignore`、基线检查 | `8ba2fff` / `7a829e9` |
| Phase 1 | 图像接入 + camera_info + debug 透传 | `cdd52a5` |
| Phase 2 | HSV 识别 + 灯条配对 + 动态调参 | `242cbb9` |
| Phase 3 | PnP + TF + `/ft/detection` | `60a1ac3` |
| Phase 4 | Alpha-Beta 跟踪 + 提前量 + Marker | `f70d427` |
| Phase 5 | 一键 launch、RViz、README、docs、bonus | 见最新 commit |

最终提交前：

```bash
git tag vision-final-test-submit
git push origin main --tags
```

打包（不要把 `build/`、`devel/`、`*.bag`、`*.mp4` 打进去）：

```bash
zip -r 视觉-姓名-学号.zip . \
  -x 'build/*' 'devel/*' 'install/*' 'lib&docs/*' '.git/*' '*.bag' '*.mp4' '*.zip'
```

演示视频单独附上；[05_演示视频脚本.md](docs/05_演示视频脚本.md) 有 2~3 分钟录制顺序。
