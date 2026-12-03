// 装甲板传统视觉检测器（纯 OpenCV，不依赖 ROS）。
//
// 设计目的：把“图像 -> 灯条 -> 灯条配对 -> 装甲板候选”这段算法与 ROS 解耦。
// 这样同一份代码可以被 ROS 节点调用，也可以被离线小工具调用，方便调参和写测试。
//
// 坐标/单位约定：
//   - 输入 BGR 图像，像素坐标；
//   - corners 顺序固定为 左上(TL) -> 右上(TR) -> 右下(BR) -> 左下(BL)；
//   - 这里只输出 2D 候选，3D 位姿在 Phase 3 的 PnP 模块里计算。

#pragma once

#include <opencv2/core.hpp>

#include <vector>

namespace ft_detector {

// 所有可调参数集中在这里。ROS 节点从 YAML / dynamic_reconfigure 填充。
struct DetectorParams {
  // ---- HSV 颜色分割 ----
  // OpenCV 的 H 范围是 [0, 180]。红色跨 0°，所以用两段区间。
  int red_h_low1 = 0;
  int red_h_high1 = 35;
  int red_h_low2 = 150;
  int red_h_high2 = 180;
  int red_s_min = 110;
  int red_v_min = 100;

  int blue_h_low = 88;
  int blue_h_high = 132;
  int blue_s_min = 110;
  int blue_v_min = 120;

  // ---- 单根灯条筛选 ----
  int min_contour_area = 25;       // 像素面积，远距离小灯条大约 30~200
  double min_aspect = 1.8;         // 长/宽，灯条是细长条
  double max_aspect = 12.0;
  double min_fill = 0.30;          // 轮廓面积 / 最小外接矩形面积
  double max_angle_deg = 35.0;     // 灯条长轴偏离竖直方向的最大角度

  // ---- 两根灯条配对 ----
  double max_height_diff_ratio = 0.35;   // |L1-L2| / avg(L)
  double max_angle_diff_deg = 12.0;      // 两根灯条角度差
  double max_y_offset_ratio = 0.50;      // |cy1-cy2| / avg(L)
  double min_gap_ratio = 1.60;           // 灯条中心距 / avg(L)
  double max_gap_ratio = 6.50;
  double large_gap_ratio = 2.90;         // 大于此值判为大装甲板
  double min_vertical_overlap_ratio = 0.50;  // 两根灯条竖直方向重叠比例

  // ---- 去重 ----
  double nms_iou_threshold = 0.30;
  double nms_center_ratio = 0.35;  // 中心距小于 ratio*min(width) 视为重复

  // ---- 地面反光抑制 ----
  // 亮灯条会在光滑地面上形成一块“倒影”，几何上很像一块板。
  // 规则：如果下方候选与上方候选水平对齐、宽度接近、竖直距离足够大，就判为倒影。
  bool suppress_reflections = true;
  double reflection_x_tolerance = 0.35;     // |dx| / max(width)
  double reflection_width_ratio = 0.50;     // |dw| / max(width)
  double reflection_min_y_gap_ratio = 1.20; // dy / upper.height
};

// 一根灯条（颜色分割后的一个细长轮廓）。
struct LightBar {
  cv::Point2f center;   // 灯条中心
  cv::Point2f top;      // 长轴端点中 y 较小的那个
  cv::Point2f bottom;   // 长轴端点中 y 较大的那个
  float length = 0.f;   // 长轴长度（像素）
  float width = 0.f;    // 短轴长度（像素）
  float angle_deg = 0.f;  // 长轴相对竖直方向的夹角，范围 [-45, 45)
  float fill = 0.f;     // 轮廓面积 / (length*width)
  float area = 0.f;     // 轮廓面积（像素）
  cv::Rect bbox;        // 像素包围盒
  std::vector<cv::Point> contour;  // 原始轮廓，调试画图用
};

// 一块装甲板候选：两根灯条 + 四个角点。
struct ArmorCandidate {
  bool is_red = false;
  bool is_large = false;
  cv::Point2f corners[4];  // TL, TR, BR, BL
  LightBar left_bar;
  LightBar right_bar;
  float gap_ratio = 0.f;   // 灯条中心距 / 灯条平均长度
  float score = 0.f;       // 配对质量，越大越可信
  cv::Rect bbox;

  cv::Point2f center() const {
    return 0.25f * (corners[0] + corners[1] + corners[2] + corners[3]);
  }
  float pixelWidth() const { return cv::norm(corners[1] - corners[0]); }
  float pixelHeight() const { return cv::norm(corners[3] - corners[0]); }
};

class ArmorDetector {
 public:
  ArmorDetector() = default;

  void setParams(const DetectorParams& params) { params_ = params; }
  const DetectorParams& params() const { return params_; }

  // 输入 BGR 图像，输出按 score 从高到低排序、已去重的装甲板候选。
  std::vector<ArmorCandidate> detect(const cv::Mat& bgr);

 private:
  // 对单一颜色的二值 mask 提取所有灯条。
  std::vector<LightBar> extractBars(const cv::Mat& mask) const;

  // 对同色灯条两两配对，生成候选板。
  std::vector<ArmorCandidate> pairBars(const std::vector<LightBar>& bars, bool is_red,
                                      const cv::Size& image_size) const;

  // 长轴角度归一化到相对竖直方向的 [-45, 45)。
  static float normalizeAngle(float angle_deg);
  // 两个灯条角度的差异，按 90° 周期折叠。
  static float angleDifference(float a, float b);
  // 判断两个候选是否高度重叠（同一块板的不同配对）。
  bool isDuplicate(const ArmorCandidate& a, const ArmorCandidate& b) const;

  DetectorParams params_;
};

}  // namespace ft_detector
