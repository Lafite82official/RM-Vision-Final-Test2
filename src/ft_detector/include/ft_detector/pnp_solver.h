// PnP 位姿解算（纯 OpenCV，不依赖 ROS）。
//
// 这里采用考核文档中的“定义一：一对灯条的四个端点”：
//   corners 顺序固定为 TL -> TR -> BR -> BL；
//   物体点顺序对应 (-W/2,-L/2,0) -> (W/2,-L/2,0) -> (W/2,L/2,0) -> (-W/2,L/2,0)。
// 解出来的装甲板坐标系：
//   x 轴：灯条中心连线方向，向右；
//   y 轴：灯条长轴方向，向下；
//   z 轴：垂直于板面，指向相机前方（右手系）。
// 单位统一为米。

#pragma once

#include <opencv2/core.hpp>

#include <vector>

#include "ft_detector/armor_detector.h"

namespace ft_detector {

struct PnPParams {
  double large_width_mm = 235.0;       // 大装甲板灯条中心距
  double small_width_mm = 120.0;       // 小装甲板灯条中心距
  double large_bar_length_mm = 55.0;   // 大装甲板灯条长度
  double small_bar_length_mm = 55.0;   // 小装甲板灯条长度

  double axis_length_m = 0.03;         // debug 坐标轴长度（米）
  double max_reprojection_error_px = 8.0;
  double min_distance_m = 0.2;
  double max_distance_m = 50.0;
};

struct ArmorPose {
  cv::Vec3d rvec = cv::Vec3d(0, 0, 0);
  cv::Vec3d tvec = cv::Vec3d(0, 0, 0);       // 相机系下，单位米
  cv::Vec4d quaternion = cv::Vec4d(0, 0, 0, 1);  // x,y,z,w
  double reprojection_error_px = 0.0;
};

class PnPSolver {
 public:
  void setParams(const PnPParams& params) { params_ = params; }
  const PnPParams& params() const { return params_; }

  // K: 3x3 CV_64F；D: 1xN 或 Nx1 CV_64F。
  void setCamera(const cv::Mat& K, const cv::Mat& D) {
    K_ = K.clone();
    D_ = D.clone();
  }
  bool hasCamera() const { return !K_.empty(); }

  bool solve(const ArmorCandidate& armor, ArmorPose* pose) const;

  // 把装甲板坐标系原点、x/y/z 轴端点投影回图像，用于画坐标轴。
  bool projectAxes(const ArmorPose& pose, double axis_length_m,
                   std::vector<cv::Point2f>* image_points) const;

 private:
  PnPParams params_;
  cv::Mat K_;
  cv::Mat D_;
};

}  // namespace ft_detector
