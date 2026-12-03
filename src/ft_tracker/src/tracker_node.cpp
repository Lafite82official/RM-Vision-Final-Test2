// ft_tracker_node —— 订阅 /ft/detection，输出 /ft/track 与 RViz Marker。
//
// 时间约定：所有 dt、header.stamp、Marker 时间都用输入 DetectionFrame 的
// header.stamp（图像时间戳），不使用 ros::Time::now()。

#include <ros/ros.h>

#include <ft_detection/DetectionFrame.h>
#include <ft_tracker/Track.h>
#include <visualization_msgs/Marker.h>

#include "ft_tracker/alpha_beta_tracker.h"

#include <cmath>
#include <string>
#include <vector>

namespace ft_tracker {

class TrackerNode {
 public:
  TrackerNode() : nh_(), pnh_("~") {
    pnh_.param<std::string>("detection_topic", detection_topic_, "/ft/detection");
    pnh_.param<std::string>("track_topic", track_topic_, "/ft/track");
    pnh_.param<std::string>("marker_topic", marker_topic_, "/ft/debug/marker");

    pnh_.param<double>("alpha", params_.alpha, 0.5);
    pnh_.param<double>("beta", params_.beta, 0.1);
    pnh_.param<double>("association_gate_m", params_.association_gate_m, 0.5);
    pnh_.param<double>("lost_timeout_s", params_.lost_timeout_s, 0.5);
    pnh_.param<double>("max_dt_s", params_.max_dt_s, 0.5);
    pnh_.param<double>("min_dt_for_velocity_s", params_.min_dt_for_velocity_s, 0.01);
    pnh_.param<double>("max_speed_mps", params_.max_speed_mps, 10.0);
    pnh_.param<double>("predict_time_s", params_.predict_time_s, 0.1);
    pnh_.param<double>("marker_scale_m", marker_scale_m_, 0.08);
    pnh_.param<double>("marker_lifetime_s", marker_lifetime_s_, 0.2);
    tracker_.setParams(params_);

    track_pub_ = nh_.advertise<ft_tracker::Track>(track_topic_, 1);
    marker_pub_ = nh_.advertise<visualization_msgs::Marker>(marker_topic_, 10);
    detection_sub_ = nh_.subscribe(detection_topic_, 1,
                                   &TrackerNode::detectionCallback, this);

    ROS_INFO_STREAM("ft_tracker detection : " << detection_topic_);
    ROS_INFO_STREAM("ft_tracker track out : " << track_topic_);
    ROS_INFO_STREAM("ft_tracker marker    : " << marker_topic_);
    ROS_INFO_STREAM("ft_tracker alpha/beta: " << params_.alpha << "/" << params_.beta
                                               << " gate=" << params_.association_gate_m
                                               << " T=" << params_.predict_time_s);
  }

 private:
  void detectionCallback(const ft_detection::DetectionFrameConstPtr& msg) {
    std::vector<TrackObservation> observations;
    observations.reserve(msg->detections.size());
    for (const auto& detection : msg->detections) {
      TrackObservation obs;
      obs.detection_id = detection.id;
      obs.is_red = detection.is_red;
      obs.is_large = detection.is_large_armor;
      obs.position = cv::Vec3d(detection.pose.position.x, detection.pose.position.y,
                               detection.pose.position.z);
      if (!std::isfinite(obs.position[0]) || !std::isfinite(obs.position[1]) ||
          !std::isfinite(obs.position[2])) {
        continue;
      }
      observations.push_back(obs);
    }

    TrackOutput output;
    const bool valid = tracker_.update(observations, msg->header.stamp.toSec(), &output);

    if (!valid) {
      if (was_active_) {
        publishDeleteAll(msg->header);
        was_active_ = false;
      }
      return;
    }

    ft_tracker::Track track;
    track.header = msg->header;
    track.id = output.id;
    track.tracking = output.tracking;
    track.position.x = output.position[0];
    track.position.y = output.position[1];
    track.position.z = output.position[2];
    track.velocity.x = output.velocity[0];
    track.velocity.y = output.velocity[1];
    track.velocity.z = output.velocity[2];
    track.position_predict.x = output.position_predict[0];
    track.position_predict.y = output.position_predict[1];
    track.position_predict.z = output.position_predict[2];
    track.is_red = output.is_red;
    track.is_large_armor = output.is_large;
    track_pub_.publish(track);

    publishMarkers(msg->header, output);
    was_active_ = true;

    ROS_INFO_STREAM_THROTTLE(
        1.0, "track id=" << track.id << " tracking=" << track.tracking << " pos=("
                         << track.position.x << "," << track.position.y << ","
                         << track.position.z << ") vel=(" << track.velocity.x << ","
                         << track.velocity.y << "," << track.velocity.z << ") pred_z="
                         << track.position_predict.z);
  }

  void publishMarker(const std_msgs::Header& header, int id, const cv::Vec3d& position,
                     float r, float g, float b, double scale, int type = visualization_msgs::Marker::SPHERE) {
    visualization_msgs::Marker marker;
    marker.header = header;
    marker.ns = "ft_track";
    marker.id = id;
    marker.type = type;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.position.x = position[0];
    marker.pose.position.y = position[1];
    marker.pose.position.z = position[2];
    marker.pose.orientation.w = 1.0;
    marker.scale.x = scale;
    marker.scale.y = scale;
    marker.scale.z = scale;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = 0.9f;
    marker.lifetime = ros::Duration(marker_lifetime_s_);
    marker_pub_.publish(marker);
  }

  void publishMarkers(const std_msgs::Header& header, const TrackOutput& output) {
    // 当前滤波位置：蓝色；T 秒后预测位置：绿色。
    publishMarker(header, 0, output.position, 0.1f, 0.4f, 1.0f, marker_scale_m_);
    publishMarker(header, 1, output.position_predict, 0.1f, 1.0f, 0.2f, marker_scale_m_);

    // 用一条黄色线段连接“现在”和“提前量”，RViz 里一眼能看出往前推了一截。
    visualization_msgs::Marker line;
    line.header = header;
    line.ns = "ft_track";
    line.id = 2;
    line.type = visualization_msgs::Marker::LINE_STRIP;
    line.action = visualization_msgs::Marker::ADD;
    line.pose.orientation.w = 1.0;
    line.scale.x = 0.015;
    line.color.r = 1.0f;
    line.color.g = 0.9f;
    line.color.b = 0.1f;
    line.color.a = 0.9f;
    line.lifetime = ros::Duration(marker_lifetime_s_);
    geometry_msgs::Point p0, p1;
    p0.x = output.position[0];
    p0.y = output.position[1];
    p0.z = output.position[2];
    p1.x = output.position_predict[0];
    p1.y = output.position_predict[1];
    p1.z = output.position_predict[2];
    line.points.push_back(p0);
    line.points.push_back(p1);
    marker_pub_.publish(line);
  }

  void publishDeleteAll(const std_msgs::Header& header) {
    visualization_msgs::Marker marker;
    marker.header = header;
    marker.ns = "ft_track";
    marker.action = visualization_msgs::Marker::DELETEALL;
    marker_pub_.publish(marker);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber detection_sub_;
  ros::Publisher track_pub_;
  ros::Publisher marker_pub_;

  AlphaBetaTracker tracker_;
  TrackerParams params_;
  std::string detection_topic_;
  std::string track_topic_;
  std::string marker_topic_;
  double marker_scale_m_ = 0.08;
  double marker_lifetime_s_ = 0.2;
  bool was_active_ = false;
};

}  // namespace ft_tracker

int main(int argc, char** argv) {
  ros::init(argc, argv, "ft_tracker");
  ft_tracker::TrackerNode node;
  ros::spin();
  return 0;
}
