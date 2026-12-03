# AI 使用记录（ai_usage.md）

> 说明：本文档由 AI 助手起草，记录了真实的协作过程。**提交前请本人逐项补充/修改“我做了什么”部分**，确保每一行都能在验收时解释。不要把它当成形式化报告。

## 1. 使用的工具 / 模型

| 工具 | 用途 |
| --- | --- |
| DeepSeek Harness（deepseek-flash 编码 agent） | 在本机读写代码、编译、跑 bag、修 bug、写文档 |
| Gemini Web（前期规划对话，用户提供 md） | 梳理考核要求、阶段拆分、风险提示 |
| OpenCV 4.2 / ROS Noetic 官方文档 | 查 `solvePnP`、`minAreaRect`、`cv_bridge`、`tf2`、`dynamic_reconfigure` 的 API |
| `rosbag` / `rostopic` / `rqt_image_view` / `rqt_reconfigure` | 回放、检查话题、肉眼验收、动态调参 |

没有复制现役工程或别人的完整仓库；参考了公开教程/文档的 API 用法，核心数据流和参数由本项目自己组织。

## 2. 分工与使用范围

AI 负责：

- 按 Phase 拆分工程结构、写 CMake/package.xml/YAML/launch/cfg；
- 写 `ArmorDetector`、`PnPSolver`、`AlphaBetaTracker` 的初版实现；
- 跑 `catkin_make`、用 bag 做 headless 验证、根据报错修代码；
- 写本文件、README、docs 和 bonus 分析的初稿。

本人负责：

- 提供环境、素材、考核文档和前期规划；
- 确认工作空间、Git、SSH、首次 push；
- Phase 1 在 `rqt_image_view` 中确认画面和 camera_info；
- **待完成**：逐行 review Phase 2–5 代码，改过/否掉的地方补充到本文；
- **待完成**：用自己机器录演示视频、填姓名学号、打 tag、发邮件。

## 3. 分阶段记录

### Phase 0：环境与基线

- AI 给出：检查 ROS/OpenCV/依赖、`rosbag info`、`camera_info`、`ft_detection` 字段、`.gitignore`。
- 我做了什么：工作空间与 GitHub 仓库已提前建好；按提示补了 `.gitignore`。
- 结果：`catkin_make` 通过；发现不同 bag 的 `frame_id` 不同（`camera_optical_frame` / `hk_camera_ca`），因此决定内参和 frame 都从 `camera_info` 动态读。

### Phase 1：图像接入

- AI 给出：`image_transport` compressed 插件订阅、`cv_bridge::toCvShare`、camera_info 缓存、限频 debug 图。
- 我做了什么：按命令跑 `roslaunch` + `rosbag play`，在 rqt 里确认画面、绿色参数文字、约 15 Hz。
- 我改了什么：暂无；Phase 1 的讲解已确认能看懂数据流。
- 结果：commit `cdd52a5`。

### Phase 2：传统视觉识别

- AI 给出：HSV 红/蓝分割、轮廓 → 灯条、灯条配对、大小板分类、NMS、地面反光抑制、dynamic_reconfigure、debug 叠加。
- 我做了什么：**待补充**（建议：用 `rqt_reconfigure` 实际拖几个滑块，记录改前/改后效果）。
- AI 在调试中改了什么：
  - OpenCV 4.2 的 `cv::boxPoints(rect, std::vector<Point2f>)` 运行时抛 `create` 断言，改为 `cv::Mat` 接输出再逐点读；
  - `min_gap_ratio` 从 1.2 调到 1.6，去掉“半截灯条硬凑”的候选；
  - 增加地面反光抑制：下方候选与上方候选水平对齐、宽度接近且竖直距离足够大时判为倒影。
- 结果：commit `242cbb9`。

### Phase 3：PnP + TF + /ft/detection

- AI 给出：灯条四端点定义、`solvePnP(IPPE)`、重投影误差过滤、旋转矩阵转四元数、TF、每帧发布 `DetectionFrame`、debug 画 XYZ 轴。
- 我做了什么：**待补充**（建议：`rostopic echo /ft/detection` 和 RViz 里看 `armor_0` 坐标轴）。
- 结果：red_4 小板位姿与参考包误差约 6 mm；blue_1 大板 z 误差约 6 cm；commit `60a1ac3`。

### Phase 4：Alpha-Beta 跟踪

- AI 给出：状态 `[p,v]`、Alpha-Beta 更新、0.5 m 关联门限、0.5 s 丢失删除、0.1 s 提前量、`/ft/track`、RViz 当前/预测 Marker + 连线。
- 我做了什么：**待补充**（建议：看 `/ft/track` 的 `tracking` 字段在漏检时变 false，以及 RViz 中绿色预测球在前方）。
- 结果：commit `f70d427`。

### Phase 5：集成与文档

- AI 给出：`demo.launch`、`demo.rviz`/`demo_camera.rviz`、README、docs、bonus 初稿。
- 我做了什么：**待补充**。
- 结果：见最新 commit。

## 4. 被否掉的 AI 方案

1. **一次性生成整个包**：考核明确“整包让 AI 一次性生成不行，直接 0 分”。改为按 Phase 拆、每阶段 commit，并让本人 review。
2. **用 `cv::KalmanFilter` 代替 Alpha-Beta**：Kalman 更“标准”，但矩阵调参和现场解释成本高；Alpha-Beta 只有几行公式，验收时能讲清楚，所以选 Alpha-Beta。
3. **用 `cv::imshow` / `cv::waitKey` 调试**：直接违反红线；全部改成 `/ft/debug/image` + `rqt_image_view`。
4. **`std::vector<cv::Point2f>` 接 `cv::boxPoints`**：在当前 OpenCV 4.2 上运行时报 `matrix_wrap.cpp create` 断言；改为 `cv::Mat` 输出。这是一个真实的“AI 方案被代码验证否掉”的例子。
5. **只靠提高 V 阈值过滤远处噪声**：会把 16 m 处的小灯条一起滤掉；改为降低 `min_contour_area` + 形态学 + 灯条长宽比/填充率组合过滤。
6. **用“y 坐标超过图像 70% 就删”过滤地面反光**：会误删位置本就靠下的真实目标；改为“与上方候选水平对齐 + 宽度接近 + 竖直距离足够大”的成对规则。
7. **先上 `armor.onnx` 再补传统视觉**：模型是 FP16，OpenCV 4.2 DNN 直接加载报 `Unsupported data type: FLOAT16`；转 FP32 后能 load 但 forward 在 Concat 形状推断失败；ONNX Runtime Python 可跑样例，但当前环境无 C++ 头文件/独立库。基础盘优先，NN 放到 `bonus/nn_attempt.md` 作为踩坑记录。

## 5. 自检

- [x] 运行时没有读 `_with_detection.bag` 的真值；它只在离线对比验证时使用（考核文档允许用它单独验证跟踪）。
- [x] 最终代码没有 `cv::imshow` / `cv::waitKey`。
- [x] 所有发出消息的 `header.stamp` 来自输入图像；没有 `ros::Time::now()`。
- [x] 阈值、尺寸、滤波参数、`T` 都在 YAML / cfg 中。
- [x] Git 历史按 Phase 分开，不是单个 “final” 提交。
- [ ] 本人能逐行解释 `armor_detector.cpp`、`pnp_solver.cpp`、`alpha_beta_tracker.cpp`（提交前请自己过一遍）。
- [ ] 本人补充“我做了什么/我改了什么”后，再提交最终版。

## 6. 对话记录

- 前期规划：`机甲大师视觉考核突击指南_2026-12-02 20_32_34.md`（用户提供）。
- 本次实现：DeepSeek Harness 会话记录，可按需导出 Markdown/JSON 附在 `docs/` 或邮件附件中。
