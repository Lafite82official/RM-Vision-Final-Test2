# 进阶第 8 项尝试记录：armor.onnx 推理

## 目标

用 `nn_model/armor.onnx` 增加 `nn` 识别模式，复用现有 PnP/跟踪链路，并给出
传统方法与 NN 在同一画面上的对比。

## 模型协议（来自 nn_model/README.md）

- 输入 `images`：`float32 [1,3,480,640]`，BGR 等比缩放 + 居中补边（补边 124），
  转 RGB，像素 /255；
- 输出 `output0`：`float32 [1,21,6300]`；
- 0–3：颜色分数（0 蓝、1 红、2 熄灭、3 其他）；
- 4–12：编号分数（哨兵、1、2、3、4、5、前哨站、基地、基地）；
- 13–20：四角点 `(x,y)`，模型画布坐标，顺序左上、左下、右下、右上；
- 分数直接可用，无 sigmoid。

## 尝试 1：OpenCV 4.2 DNN 直接加载

```text
cv2.dnn.readNetFromONNX("armor.onnx")
→ Unsupported data type: FLOAT16
```

OpenCV 4.2 的 ONNX importer 不支持 FP16 initializer，直接失败。

## 尝试 2：FP16 → FP32 转换 + 图手术

用 `onnx` Python 包做了：

1. 147 个 FP16 initializer 转 FP32；
2. 去掉输入/输出 `Cast`（模型图里 Cast 节点顺序还不在拓扑序上）；
3. `Split` 的第二输入改成 `split` 属性（OpenCV 4.2 的 parser 需要）；
4. `Resize`（实际是 `scales=[1,1,2,2]`）改成 `Upsample`；
5. 拓扑排序后 `cv2.dnn.readNetFromONNX` 能 **load**。

但 `net.forward()` 在某个 `Concat` 上报：

```text
Inconsistent shape for ConcatLayer in getMemoryShapes
```

说明 OpenCV 4.2 对该模型某些层的形状推断仍不兼容。没有继续硬改，因为每改一层
都可能引入数值偏差，且基础盘优先。

## 尝试 3：ONNX Runtime（Python）

把图降到 opset 9 / IR 4（去掉 `dilations`、`allowzero`，`Upsample` 用 scales 输入），
`onnxruntime` 1.16.3 CPU 可以跑：

```text
input  images [1,3,480,640] float32
output graph_output_cast_0 [1,21,6300] float32
sample_1.jpg 单帧约 123 ms（CPU）
color score 0.9 左右，8 个候选
```

样例图上前几个候选的角点能落在装甲板附近，说明模型/协议理解是对的。

## 为什么没有接进主链路

- 当前环境只有 Python 版 `onnxruntime`，wheel 里没有 C++ 头文件/独立 `libonnxruntime.so`，
  而考核建议 C++ 后端；
- OpenCV 4.2 DNN 的 forward 仍不兼容；
- 单帧 123 ms（CPU）会显著拖慢 1440×1080 链路，需要先做 ROI/多线程；
- 基础 70 分和 badcase 分析的优先级更高。

## 如果继续做

1. 用 ONNX Runtime 官方 C++ release（带头文件和 so）或 OpenVINO；
2. 把 FP32 模型随仓库/素材包提供，避免运行时转换；
3. `detector_mode: tradition|nn` 参数切换，NN 输出角点后复用 `PnPSolver`；
4. 预处理严格按协议：等比缩放、居中补边 124、RGB、/255；
5. 置信度阈值 + 四点外接框 NMS + 角点顺序重排（模型 TL,BL,BR,TR → 我们 TL,TR,BR,BL）；
6. 记录平均/P95 单帧耗时，和传统方法同画面比较。

## 诚实性

- 没有把 `_with_detection.bag` 当真值训练/调参；
- 没有把模型文件提交进仓库（在 `lib&docs/`，已忽略）；
- 以上是真实尝试记录，不是“已完成”的声明。
