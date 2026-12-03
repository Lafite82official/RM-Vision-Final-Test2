#include "ft_tracker/alpha_beta_tracker.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ft_tracker {
namespace {

bool isFinite(const cv::Vec3d& v) {
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

double clampComponent(double v, double limit) {
  return std::max(-limit, std::min(limit, v));
}

}  // namespace

void AlphaBetaTracker::reset() {
  active_ = false;
  tracking_ = false;
  id_ = 0;
  last_stamp_sec_ = -1.0;
  last_observation_sec_ = -1.0;
  position_ = cv::Vec3d(0, 0, 0);
  velocity_ = cv::Vec3d(0, 0, 0);
  is_red_ = false;
  is_large_ = false;
}

void AlphaBetaTracker::fillOutput(TrackOutput* output) const {
  if (output == nullptr) return;
  output->id = id_;
  output->tracking = tracking_;
  output->position = position_;
  output->velocity = velocity_;
  output->position_predict = position_ + velocity_ * params_.predict_time_s;
  output->is_red = is_red_;
  output->is_large = is_large_;
}

bool AlphaBetaTracker::update(const std::vector<TrackObservation>& observations,
                              double stamp_sec, TrackOutput* output) {
  if (output == nullptr || !std::isfinite(stamp_sec)) return false;

  // bag 循环回放时时间戳会倒退；直接清掉旧轨迹，下一帧重新捕获。
  if (last_stamp_sec_ >= 0.0 && stamp_sec < last_stamp_sec_) {
    reset();
  }

  const double dt = (last_stamp_sec_ >= 0.0) ? (stamp_sec - last_stamp_sec_) : 0.0;
  if (last_stamp_sec_ >= 0.0 && dt > params_.max_dt_s) {
    // 丢帧太久，速度模型已经不可信，重置后重新捕获。
    reset();
  }

  // 预测步：即使本帧没有观测，也把轨迹往前推 dt。
  const double effective_dt = (last_stamp_sec_ >= 0.0) ? dt : 0.0;
  if (active_ && effective_dt > 0.0) {
    position_ += velocity_ * effective_dt;
  }
  last_stamp_sec_ = stamp_sec;

  if (active_) {
    // 数据关联：在预测位置附近找最近的一个观测，超过门限就不认。
    int best_index = -1;
    double best_distance = params_.association_gate_m;
    for (size_t i = 0; i < observations.size(); ++i) {
      if (!isFinite(observations[i].position)) continue;
      const double distance = cv::norm(observations[i].position - position_);
      if (distance < best_distance) {
        best_distance = distance;
        best_index = static_cast<int>(i);
      }
    }

    if (best_index >= 0) {
      const TrackObservation& obs = observations[best_index];
      const cv::Vec3d residual = obs.position - position_;
      position_ += params_.alpha * residual;
      if (effective_dt >= params_.min_dt_for_velocity_s) {
        velocity_ += (params_.beta / effective_dt) * residual;
        for (int k = 0; k < 3; ++k) {
          velocity_[k] = clampComponent(velocity_[k], params_.max_speed_mps);
        }
      }
      tracking_ = true;
      last_observation_sec_ = stamp_sec;
      is_red_ = obs.is_red;
      is_large_ = obs.is_large;
      fillOutput(output);
      return true;
    }

    // 本帧没有匹配观测：继续纯预测。
    tracking_ = false;
    if (last_observation_sec_ >= 0.0 &&
        (stamp_sec - last_observation_sec_) > params_.lost_timeout_s) {
      reset();
      // reset() 会把 last_stamp 清成 -1；这里恢复本帧时间，保证下一帧 dt 正确。
      last_stamp_sec_ = stamp_sec;
      // 轨迹已删除；如果本帧还有别的检测，下面会按“重新捕获”处理。
    } else {
      fillOutput(output);
      return true;
    }
  }

  // 没有活跃轨迹：从本帧检测中选一个（最近的目标，即 z 最小）并锁定。
  if (!active_) {
    if (observations.empty()) return false;
    int best_index = -1;
    double best_z = std::numeric_limits<double>::max();
    for (size_t i = 0; i < observations.size(); ++i) {
      if (!isFinite(observations[i].position)) continue;
      if (observations[i].position[2] < best_z) {
        best_z = observations[i].position[2];
        best_index = static_cast<int>(i);
      }
    }
    if (best_index < 0) return false;

    const TrackObservation& obs = observations[best_index];
    active_ = true;
    tracking_ = true;
    id_ = next_id_++;
    position_ = obs.position;
    velocity_ = cv::Vec3d(0, 0, 0);
    last_observation_sec_ = stamp_sec;
    is_red_ = obs.is_red;
    is_large_ = obs.is_large;
    fillOutput(output);
    return true;
  }

  return false;
}

}  // namespace ft_tracker
