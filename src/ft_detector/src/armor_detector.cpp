#include "ft_detector/armor_detector.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace ft_detector {
namespace {

constexpr float kPi = 3.14159265358979323846f;

struct Edge {
  float length = 0.f;
  cv::Point2f a;
  cv::Point2f b;
};

// 用 4 个点计算像素包围盒，并裁剪到图像范围内。
cv::Rect bboxFromPoints(const cv::Point2f* points, int count, const cv::Size& image_size) {
  float min_x = std::numeric_limits<float>::max();
  float min_y = std::numeric_limits<float>::max();
  float max_x = std::numeric_limits<float>::lowest();
  float max_y = std::numeric_limits<float>::lowest();
  for (int i = 0; i < count; ++i) {
    min_x = std::min(min_x, points[i].x);
    min_y = std::min(min_y, points[i].y);
    max_x = std::max(max_x, points[i].x);
    max_y = std::max(max_y, points[i].y);
  }
  const int x0 = std::max(0, std::min(image_size.width - 1, static_cast<int>(std::floor(min_x))));
  const int y0 = std::max(0, std::min(image_size.height - 1, static_cast<int>(std::floor(min_y))));
  const int x1 = std::max(0, std::min(image_size.width - 1, static_cast<int>(std::ceil(max_x))));
  const int y1 = std::max(0, std::min(image_size.height - 1, static_cast<int>(std::ceil(max_y))));
  return cv::Rect(x0, y0, std::max(1, x1 - x0), std::max(1, y1 - y0));
}

}  // namespace

float ArmorDetector::normalizeAngle(float angle_deg) {
  // 灯条长轴可能朝上或朝下，atan2 会给出 ±90° 附近的值。
  // 先折叠到 [0,180)，再映射到相对竖直方向的 [-45,45)。
  float a = std::fmod(angle_deg, 180.0f);
  if (a < 0.0f) a += 180.0f;
  if (a >= 90.0f) a -= 180.0f;
  if (a >= 45.0f) a -= 90.0f;
  if (a < -45.0f) a += 90.0f;
  return a;
}

float ArmorDetector::angleDifference(float a, float b) {
  // 两根灯条都接近竖直，角度差按 90° 周期折叠，避免 +89° 和 -89° 被算成 178°。
  float d = std::fabs(a - b);
  d = std::fmod(d, 90.0f);
  return std::min(d, 90.0f - d);
}

std::vector<LightBar> ArmorDetector::extractBars(const cv::Mat& mask) const {
  std::vector<LightBar> bars;

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  for (const auto& contour : contours) {
    const double area = cv::contourArea(contour);
    if (area < params_.min_contour_area) continue;

    // 用最小外接旋转矩形描述灯条。boxPoints 返回 4 个角点（顺序不保证）。
    const cv::RotatedRect rect = cv::minAreaRect(contour);
    // OpenCV 4.2 的 boxPoints 对 std::vector<Point2f> 的 OutputArray 支持有坑，
    // 这里用 cv::Mat 接输出，再逐点读成 Point2f，兼容性最好。
    cv::Mat point_mat;
    cv::boxPoints(rect, point_mat);
    std::array<cv::Point2f, 4> points;
    for (int i = 0; i < 4; ++i) {
      points[i] = cv::Point2f(point_mat.at<float>(i, 0), point_mat.at<float>(i, 1));
    }

    // 4 条边中，两条短边和两条长边各自相对。
    // 长轴 = 两条短边中点连线；这样不依赖 minAreaRect 的 angle 语义。
    std::array<Edge, 4> edges;
    for (int i = 0; i < 4; ++i) {
      const cv::Point2f& a = points[i];
      const cv::Point2f& b = points[(i + 1) % 4];
      edges[i].a = a;
      edges[i].b = b;
      edges[i].length = static_cast<float>(cv::norm(b - a));
    }
    std::sort(edges.begin(), edges.end(),
              [](const Edge& lhs, const Edge& rhs) { return lhs.length < rhs.length; });

    const Edge& short1 = edges[0];
    const Edge& short2 = edges[1];
    const Edge& long1 = edges[2];
    const Edge& long2 = edges[3];

    cv::Point2f p1 = 0.5f * (short1.a + short1.b);
    cv::Point2f p2 = 0.5f * (short2.a + short2.b);
    const float long_len = 0.5f * (long1.length + long2.length);
    const float short_len = 0.5f * (short1.length + short2.length);
    if (long_len < 1.f || short_len < 1.f) continue;

    const float aspect = long_len / short_len;
    if (aspect < params_.min_aspect || aspect > params_.max_aspect) continue;

    const float fill = static_cast<float>(area) / (long_len * short_len);
    if (fill < params_.min_fill) continue;

    // p1/p2 是长轴两个端点。让 p1 在上方（y 更小），方便统一角点顺序。
    if (p1.y > p2.y) std::swap(p1, p2);
    const float angle = normalizeAngle(std::atan2(p2.y - p1.y, p2.x - p1.x) * 180.0f / kPi);
    if (std::fabs(angle) > params_.max_angle_deg) continue;

    LightBar bar;
    bar.center = 0.5f * (p1 + p2);
    bar.top = p1;
    bar.bottom = p2;
    bar.length = long_len;
    bar.width = short_len;
    bar.angle_deg = angle;
    bar.fill = fill;
    bar.area = static_cast<float>(area);
    bar.bbox = bboxFromPoints(points.data(), 4, mask.size());
    bar.contour = contour;
    bars.push_back(std::move(bar));
  }

  return bars;
}

std::vector<ArmorCandidate> ArmorDetector::pairBars(const std::vector<LightBar>& bars,
                                                    bool is_red,
                                                    const cv::Size& image_size) const {
  std::vector<ArmorCandidate> candidates;

  for (size_t i = 0; i < bars.size(); ++i) {
    for (size_t j = i + 1; j < bars.size(); ++j) {
      const LightBar* left = &bars[i];
      const LightBar* right = &bars[j];
      if (left->center.x > right->center.x) std::swap(left, right);

      const float avg_len = 0.5f * (left->length + right->length);
      if (avg_len < 1.f) continue;

      // 1) 两根灯条长度接近
      const float height_diff = std::fabs(left->length - right->length) / avg_len;
      if (height_diff > params_.max_height_diff_ratio) continue;

      // 2) 两根灯条接近平行
      const float angle_diff = angleDifference(left->angle_deg, right->angle_deg);
      if (angle_diff > params_.max_angle_diff_deg) continue;

      // 3) 水平间距符合装甲板比例
      const float gap = right->center.x - left->center.x;
      if (gap <= 0.f) continue;
      const float gap_ratio = gap / avg_len;
      if (gap_ratio < params_.min_gap_ratio || gap_ratio > params_.max_gap_ratio) continue;

      // 4) 两根灯条高度（中心 y）不能差太多
      if (std::fabs(left->center.y - right->center.y) > params_.max_y_offset_ratio * avg_len) {
        continue;
      }

      // 5) 竖直方向要有足够重叠，避免把上下错开的两根灯条硬凑成一块板
      const float l_top = std::min(left->top.y, left->bottom.y);
      const float l_bottom = std::max(left->top.y, left->bottom.y);
      const float r_top = std::min(right->top.y, right->bottom.y);
      const float r_bottom = std::max(right->top.y, right->bottom.y);
      const float overlap = std::max(0.f, std::min(l_bottom, r_bottom) - std::max(l_top, r_top));
      if (overlap / std::min(left->length, right->length) < params_.min_vertical_overlap_ratio) {
        continue;
      }

      ArmorCandidate candidate;
      candidate.is_red = is_red;
      candidate.is_large = gap_ratio > static_cast<float>(params_.large_gap_ratio);
      candidate.left_bar = *left;
      candidate.right_bar = *right;
      candidate.gap_ratio = gap_ratio;
      candidate.corners[0] = left->top;      // TL
      candidate.corners[1] = right->top;     // TR
      candidate.corners[2] = right->bottom;  // BR
      candidate.corners[3] = left->bottom;   // BL

      candidate.bbox = bboxFromPoints(candidate.corners, 4, image_size);

      // 评分只用于同一位置多个配对假说之间的取舍。
      const float angle_penalty = angle_diff / std::max(1e-3f, static_cast<float>(params_.max_angle_diff_deg));
      candidate.score = 0.5f * (left->fill + right->fill)
                        - 0.15f * angle_penalty
                        - 0.15f * height_diff;

      candidates.push_back(std::move(candidate));
    }
  }

  return candidates;
}

bool ArmorDetector::isDuplicate(const ArmorCandidate& a, const ArmorCandidate& b) const {
  // 同一块板可能被多组灯条配对出来，保留 score 最高的一个。
  const cv::Rect inter = a.bbox & b.bbox;
  const float inter_area = static_cast<float>(inter.area());
  const float union_area = static_cast<float>(a.bbox.area() + b.bbox.area()) - inter_area;
  const float iou = union_area > 1e-3f ? inter_area / union_area : 0.f;
  if (iou > static_cast<float>(params_.nms_iou_threshold)) return true;

  const float center_dist = static_cast<float>(cv::norm(a.center() - b.center()));
  const float min_width = std::min(a.pixelWidth(), b.pixelWidth());
  return center_dist < static_cast<float>(params_.nms_center_ratio) * std::max(1.f, min_width);
}

std::vector<ArmorCandidate> ArmorDetector::detect(const cv::Mat& bgr) {
  std::vector<ArmorCandidate> all_candidates;
  if (bgr.empty()) return all_candidates;

  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

  // ---- 蓝色：一段 H 区间 ----
  cv::Mat blue_mask;
  cv::inRange(hsv,
              cv::Scalar(params_.blue_h_low, params_.blue_s_min, params_.blue_v_min),
              cv::Scalar(params_.blue_h_high, 255, 255),
              blue_mask);

  // ---- 红色：H 跨 0°，用两段区间取并集 ----
  cv::Mat red_mask1, red_mask2, red_mask;
  cv::inRange(hsv,
              cv::Scalar(params_.red_h_low1, params_.red_s_min, params_.red_v_min),
              cv::Scalar(params_.red_h_high1, 255, 255),
              red_mask1);
  cv::inRange(hsv,
              cv::Scalar(params_.red_h_low2, params_.red_s_min, params_.red_v_min),
              cv::Scalar(params_.red_h_high2, 255, 255),
              red_mask2);
  cv::bitwise_or(red_mask1, red_mask2, red_mask);

  // 竖直方向闭运算，把灯条内部断裂/噪点连起来；再轻微开运算去掉孤立小点。
  const cv::Mat close_kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 5));
  const cv::Mat open_kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2, 2));
  auto clean_mask = [&](cv::Mat& mask) {
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, close_kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, open_kernel);
  };
  clean_mask(blue_mask);
  clean_mask(red_mask);

  const std::vector<LightBar> blue_bars = extractBars(blue_mask);
  const std::vector<LightBar> red_bars = extractBars(red_mask);

  std::vector<ArmorCandidate> blue_candidates = pairBars(blue_bars, false, bgr.size());
  std::vector<ArmorCandidate> red_candidates = pairBars(red_bars, true, bgr.size());

  all_candidates.reserve(blue_candidates.size() + red_candidates.size());
  all_candidates.insert(all_candidates.end(), blue_candidates.begin(), blue_candidates.end());
  all_candidates.insert(all_candidates.end(), red_candidates.begin(), red_candidates.end());

  // 按配对质量排序，再做 NMS 去重。
  std::sort(all_candidates.begin(), all_candidates.end(),
            [](const ArmorCandidate& lhs, const ArmorCandidate& rhs) {
              return lhs.score > rhs.score;
            });

  std::vector<ArmorCandidate> kept;
  kept.reserve(all_candidates.size());
  for (const auto& candidate : all_candidates) {
    bool duplicate = false;
    for (const auto& accepted : kept) {
      if (isDuplicate(candidate, accepted)) {
        duplicate = true;
        break;
      }
    }
    if (!duplicate) kept.push_back(candidate);
  }

  // 地面反光抑制：倒影通常在真实灯条正下方，宽度接近，竖直距离较大。
  if (params_.suppress_reflections && kept.size() > 1) {
    std::vector<bool> remove(kept.size(), false);
    for (size_t lower_idx = 0; lower_idx < kept.size(); ++lower_idx) {
      const ArmorCandidate& lower = kept[lower_idx];
      for (size_t upper_idx = 0; upper_idx < kept.size(); ++upper_idx) {
        if (lower_idx == upper_idx) continue;
        const ArmorCandidate& upper = kept[upper_idx];
        if (upper.center().y >= lower.center().y) continue;

        const float dy = lower.center().y - upper.center().y;
        if (dy < static_cast<float>(params_.reflection_min_y_gap_ratio) * upper.pixelHeight()) {
          continue;
        }
        const float dx = std::fabs(lower.center().x - upper.center().x);
        const float max_width = std::max(upper.pixelWidth(), lower.pixelWidth());
        if (max_width < 1.f) continue;
        if (dx > static_cast<float>(params_.reflection_x_tolerance) * max_width) continue;

        const float dw = std::fabs(upper.pixelWidth() - lower.pixelWidth());
        if (dw > static_cast<float>(params_.reflection_width_ratio) * max_width) continue;

        remove[lower_idx] = true;
        break;
      }
    }
    std::vector<ArmorCandidate> filtered;
    filtered.reserve(kept.size());
    for (size_t i = 0; i < kept.size(); ++i) {
      if (!remove[i]) filtered.push_back(kept[i]);
    }
    kept.swap(filtered);
  }

  return kept;
}

}  // namespace ft_detector
