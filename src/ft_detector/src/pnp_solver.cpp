#include "ft_detector/pnp_solver.h"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace ft_detector {
namespace {

bool isFinite(double v) { return std::isfinite(v); }

// 旋转矩阵 -> 四元数（x,y,z,w），并归一化。
cv::Vec4d rotationToQuaternion(const cv::Mat& R) {
  const double trace = R.at<double>(0, 0) + R.at<double>(1, 1) + R.at<double>(2, 2);
  double x = 0.0, y = 0.0, z = 0.0, w = 1.0;

  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    w = 0.25 * s;
    x = (R.at<double>(2, 1) - R.at<double>(1, 2)) / s;
    y = (R.at<double>(0, 2) - R.at<double>(2, 0)) / s;
    z = (R.at<double>(1, 0) - R.at<double>(0, 1)) / s;
  } else if (R.at<double>(0, 0) > R.at<double>(1, 1) && R.at<double>(0, 0) > R.at<double>(2, 2)) {
    const double s = std::sqrt(1.0 + R.at<double>(0, 0) - R.at<double>(1, 1) - R.at<double>(2, 2)) * 2.0;
    w = (R.at<double>(2, 1) - R.at<double>(1, 2)) / s;
    x = 0.25 * s;
    y = (R.at<double>(0, 1) + R.at<double>(1, 0)) / s;
    z = (R.at<double>(0, 2) + R.at<double>(2, 0)) / s;
  } else if (R.at<double>(1, 1) > R.at<double>(2, 2)) {
    const double s = std::sqrt(1.0 + R.at<double>(1, 1) - R.at<double>(0, 0) - R.at<double>(2, 2)) * 2.0;
    w = (R.at<double>(0, 2) - R.at<double>(2, 0)) / s;
    x = (R.at<double>(0, 1) + R.at<double>(1, 0)) / s;
    y = 0.25 * s;
    z = (R.at<double>(1, 2) + R.at<double>(2, 1)) / s;
  } else {
    const double s = std::sqrt(1.0 + R.at<double>(2, 2) - R.at<double>(0, 0) - R.at<double>(1, 1)) * 2.0;
    w = (R.at<double>(1, 0) - R.at<double>(0, 1)) / s;
    x = (R.at<double>(0, 2) + R.at<double>(2, 0)) / s;
    y = (R.at<double>(1, 2) + R.at<double>(2, 1)) / s;
    z = 0.25 * s;
  }

  const double norm = std::sqrt(x * x + y * y + z * z + w * w);
  if (norm < 1e-12) return cv::Vec4d(0, 0, 0, 1);
  return cv::Vec4d(x / norm, y / norm, z / norm, w / norm);
}

}  // namespace

bool PnPSolver::solve(const ArmorCandidate& armor, ArmorPose* pose) const {
  if (pose == nullptr || K_.empty() || D_.empty()) return false;

  // 灯条端点定义的物理尺寸：宽 W、灯条长 L，单位从 mm 换成 m。
  const double width = (armor.is_large ? params_.large_width_mm : params_.small_width_mm) / 1000.0;
  const double length =
      (armor.is_large ? params_.large_bar_length_mm : params_.small_bar_length_mm) / 1000.0;

  const std::vector<cv::Point3f> object_points{
      cv::Point3f(static_cast<float>(-width / 2.0), static_cast<float>(-length / 2.0), 0.f),
      cv::Point3f(static_cast<float>(width / 2.0), static_cast<float>(-length / 2.0), 0.f),
      cv::Point3f(static_cast<float>(width / 2.0), static_cast<float>(length / 2.0), 0.f),
      cv::Point3f(static_cast<float>(-width / 2.0), static_cast<float>(length / 2.0), 0.f)};
  const std::vector<cv::Point2f> image_points{
      armor.corners[0], armor.corners[1], armor.corners[2], armor.corners[3]};

  cv::Vec3d rvec, tvec;
  try {
    // IPPE 专门用于共面 4 点，数值上比迭代法更稳。
    if (!cv::solvePnP(object_points, image_points, K_, D_, rvec, tvec, false, cv::SOLVEPNP_IPPE)) {
      return false;
    }
  } catch (const cv::Exception&) {
    return false;
  }

  for (int i = 0; i < 3; ++i) {
    if (!isFinite(rvec[i]) || !isFinite(tvec[i])) return false;
  }
  if (tvec[2] < params_.min_distance_m || tvec[2] > params_.max_distance_m) return false;

  // 重投影误差：把物体点再投回图像，和检测到的角点比较。
  std::vector<cv::Point2f> reprojected;
  try {
    cv::projectPoints(object_points, rvec, tvec, K_, D_, reprojected);
  } catch (const cv::Exception&) {
    return false;
  }
  double error_sum = 0.0;
  for (size_t i = 0; i < reprojected.size(); ++i) {
    error_sum += cv::norm(reprojected[i] - image_points[i]);
  }
  const double mean_error = error_sum / static_cast<double>(reprojected.size());
  if (!isFinite(mean_error) || mean_error > params_.max_reprojection_error_px) return false;

  cv::Mat rotation;
  cv::Rodrigues(rvec, rotation);

  pose->rvec = rvec;
  pose->tvec = tvec;
  pose->quaternion = rotationToQuaternion(rotation);
  pose->reprojection_error_px = mean_error;
  return true;
}

bool PnPSolver::projectAxes(const ArmorPose& pose, double axis_length_m,
                            std::vector<cv::Point2f>* image_points) const {
  if (image_points == nullptr || K_.empty() || D_.empty()) return false;

  const std::vector<cv::Point3f> axis_points{
      cv::Point3f(0.f, 0.f, 0.f),
      cv::Point3f(static_cast<float>(axis_length_m), 0.f, 0.f),
      cv::Point3f(0.f, static_cast<float>(axis_length_m), 0.f),
      cv::Point3f(0.f, 0.f, static_cast<float>(axis_length_m))};

  try {
    cv::projectPoints(axis_points, pose.rvec, pose.tvec, K_, D_, *image_points);
  } catch (const cv::Exception&) {
    return false;
  }
  return image_points->size() == axis_points.size();
}

}  // namespace ft_detector
