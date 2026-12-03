// Alpha-Beta 单目标跟踪器（纯 C++/OpenCV，不依赖 ROS）。
//
// 状态：位置 p=[x,y,z]，速度 v=[vx,vy,vz]；观测 z=[x,y,z]。
// 每帧先预测：p = p + v*dt
// 有观测时修正：r = z - p; p += alpha*r; v += beta*r/dt
// 这就是最朴素的“位置平滑 + 速度估计”，没有矩阵，现场验收容易讲清楚。

#pragma once

#include <opencv2/core.hpp>

#include <cstdint>
#include <vector>

namespace ft_tracker {

struct TrackerParams {
  double alpha = 0.5;                   // 位置修正增益
  double beta = 0.1;                    // 速度修正增益
  double association_gate_m = 0.5;      // 数据关联门限（米）
  double lost_timeout_s = 0.5;          // 连续丢失多久删除轨迹
  double max_dt_s = 0.5;                // 两帧间隔过大则重置（丢帧/回放跳变）
  double min_dt_for_velocity_s = 0.01;  // dt 太小时不更新速度，避免噪声放大
  double max_speed_mps = 10.0;          // 速度分量限幅
  double predict_time_s = 0.1;          // 提前量 T
};

struct TrackObservation {
  uint32_t detection_id = 0;
  bool is_red = false;
  bool is_large = false;
  cv::Vec3d position = cv::Vec3d(0, 0, 0);  // 相机系，米
};

struct TrackOutput {
  uint32_t id = 0;
  bool tracking = false;
  cv::Vec3d position = cv::Vec3d(0, 0, 0);
  cv::Vec3d velocity = cv::Vec3d(0, 0, 0);
  cv::Vec3d position_predict = cv::Vec3d(0, 0, 0);
  bool is_red = false;
  bool is_large = false;
};

class AlphaBetaTracker {
 public:
  void setParams(const TrackerParams& params) { params_ = params; }
  const TrackerParams& params() const { return params_; }

  // 清空当前轨迹；next_id 不重置，保证轨迹 ID 单调递增。
  void reset();

  bool active() const { return active_; }

  // stamp_sec 用输入图像的 header.stamp.toSec()，不要用 ros::Time::now()。
  // 返回 true 表示有轨迹（tracking=true 表示本帧有观测，false 表示纯预测）。
  bool update(const std::vector<TrackObservation>& observations, double stamp_sec,
              TrackOutput* output);

 private:
  void fillOutput(TrackOutput* output) const;

  TrackerParams params_;
  bool active_ = false;
  bool tracking_ = false;
  uint32_t id_ = 0;
  uint32_t next_id_ = 1;
  double last_stamp_sec_ = -1.0;
  double last_observation_sec_ = -1.0;
  cv::Vec3d position_ = cv::Vec3d(0, 0, 0);
  cv::Vec3d velocity_ = cv::Vec3d(0, 0, 0);
  bool is_red_ = false;
  bool is_large_ = false;
};

}  // namespace ft_tracker
