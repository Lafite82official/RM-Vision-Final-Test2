// ft_detector_node —— 装甲板检测的 ROS 外壳。
//
// 数据流：
//   compressed image -> image_transport 解压 -> cv_bridge -> cv::Mat
//   -> ArmorDetector（HSV/轮廓/配对） -> 候选装甲板
//   -> 画到 /ft/debug/image（限频） -> rqt_image_view
//
// Phase 2 只做 2D 识别；Phase 3 才会把候选板送进 solvePnP 并发布 /ft/detection。

#include <ros/ros.h>

#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>

#include <image_transport/image_transport.h>
#include <image_transport/transport_hints.h>
#include <cv_bridge/cv_bridge.h>

#include <dynamic_reconfigure/server.h>
#include <ft_detector/ArmorDetectorConfig.h>

#include "ft_detector/armor_detector.h"

#include <opencv2/opencv.hpp>

#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace ft_detector {

class DetectorNode {
 public:
  DetectorNode() : nh_(), pnh_("~"), it_(nh_), dyn_server_(pnh_) {
    // ---- 非动态参数：话题、队列、调试图频率 ----
    pnh_.param<std::string>("image_topic", image_topic_, "/hk_camera/image_raw");
    pnh_.param<std::string>("camera_info_topic", camera_info_topic_, "/hk_camera/camera_info");
    pnh_.param<std::string>("debug_image_topic", debug_image_topic_, "/ft/debug/image");
    pnh_.param<int>("queue_size", queue_size_, 2);
    pnh_.param<double>("debug_publish_rate", debug_publish_rate_, 15.0);
    pnh_.param<bool>("draw_camera_info", draw_camera_info_, true);
    if (queue_size_ < 1) queue_size_ = 1;

    // ---- 动态参数：HSV、灯条筛选、配对阈值 ----
    // setCallback 会立刻用参数服务器上的值调用一次，所以 YAML 会覆盖 cfg 默认值。
    dyn_server_.setCallback(
        [this](ft_detector::ArmorDetectorConfig& config, uint32_t level) {
          reconfigureCallback(config, level);
        });

    camera_info_sub_ = nh_.subscribe(camera_info_topic_, 1,
                                     &DetectorNode::cameraInfoCallback, this);

    // base topic 是 /hk_camera/image_raw，compressed 插件自动订阅 <base>/compressed。
    image_transport::TransportHints hints("compressed", ros::TransportHints(), pnh_);
    image_sub_ = it_.subscribe(image_topic_, queue_size_,
                               &DetectorNode::imageCallback, this, hints);

    debug_pub_ = nh_.advertise<sensor_msgs::Image>(debug_image_topic_, 1);

    ROS_INFO_STREAM("ft_detector image input : " << image_topic_ << " (compressed transport)");
    ROS_INFO_STREAM("ft_detector camera_info  : " << camera_info_topic_);
    ROS_INFO_STREAM("ft_detector debug image  : " << debug_image_topic_);
    ROS_INFO_STREAM("ft_detector queue_size   : " << queue_size_);
  }

 private:
  void reconfigureCallback(ft_detector::ArmorDetectorConfig& config, uint32_t /*level*/) {
    DetectorParams params;
    params.red_h_low1 = config.red_h_low1;
    params.red_h_high1 = config.red_h_high1;
    params.red_h_low2 = config.red_h_low2;
    params.red_h_high2 = config.red_h_high2;
    params.red_s_min = config.red_s_min;
    params.red_v_min = config.red_v_min;

    params.blue_h_low = config.blue_h_low;
    params.blue_h_high = config.blue_h_high;
    params.blue_s_min = config.blue_s_min;
    params.blue_v_min = config.blue_v_min;

    params.min_contour_area = config.min_contour_area;
    params.min_aspect = config.min_aspect;
    params.max_aspect = config.max_aspect;
    params.min_fill = config.min_fill;
    params.max_angle_deg = config.max_angle_deg;

    params.max_height_diff_ratio = config.max_height_diff_ratio;
    params.max_angle_diff_deg = config.max_angle_diff_deg;
    params.max_y_offset_ratio = config.max_y_offset_ratio;
    params.min_gap_ratio = config.min_gap_ratio;
    params.max_gap_ratio = config.max_gap_ratio;
    params.large_gap_ratio = config.large_gap_ratio;
    params.min_vertical_overlap_ratio = config.min_vertical_overlap_ratio;

    params.nms_iou_threshold = config.nms_iou_threshold;
    params.nms_center_ratio = config.nms_center_ratio;

    params.suppress_reflections = config.suppress_reflections;
    params.reflection_x_tolerance = config.reflection_x_tolerance;
    params.reflection_width_ratio = config.reflection_width_ratio;
    params.reflection_min_y_gap_ratio = config.reflection_min_y_gap_ratio;

    detector_.setParams(params);

    ROS_INFO_STREAM_THROTTLE(
        2.0, "detector params: red H=[" << params.red_h_low1 << "," << params.red_h_high1
                                        << "]|[" << params.red_h_low2 << "," << params.red_h_high2
                                        << "] blue H=[" << params.blue_h_low << ","
                                        << params.blue_h_high << "] min_area="
                                        << params.min_contour_area << " large_gap_ratio="
                                        << params.large_gap_ratio);
  }

  void cameraInfoCallback(const sensor_msgs::CameraInfoConstPtr& msg) {
    std::lock_guard<std::mutex> lock(camera_info_mutex_);
    camera_info_ = *msg;
    has_camera_info_ = true;

    if (!camera_info_logged_) {
      camera_info_logged_ = true;
      ROS_INFO_STREAM("camera_info: " << msg->width << "x" << msg->height
                                      << " frame_id=" << msg->header.frame_id
                                      << " distortion=" << msg->distortion_model);
      ROS_INFO_STREAM("  K = [" << msg->K[0] << ", " << msg->K[1] << ", " << msg->K[2] << "; "
                                << msg->K[3] << ", " << msg->K[4] << ", " << msg->K[5] << "; "
                                << msg->K[6] << ", " << msg->K[7] << ", " << msg->K[8] << "]");
      ROS_INFO_STREAM("  D = [" << msg->D[0] << ", " << msg->D[1] << ", " << msg->D[2] << ", "
                                << msg->D[3] << ", " << msg->D[4] << "]");
    }
  }

  void imageCallback(const sensor_msgs::ImageConstPtr& msg) {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      // 浅拷贝：只在本次回调内使用，不做无谓的 1440x1080 复制。
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception& e) {
      ROS_ERROR_STREAM_THROTTLE(2.0, "cv_bridge exception: " << e.what());
      return;
    }

    ++frame_count_;

    // 检测每帧都跑；调试图才限频。
    const std::vector<ArmorCandidate> candidates = detector_.detect(cv_ptr->image);

    ROS_INFO_STREAM_THROTTLE(2.0, "frame " << frame_count_ << " detections="
                                           << candidates.size());

    if (!shouldPublishDebug(msg->header.stamp)) return;

    cv::Mat debug = cv_ptr->image.clone();  // 要画图，必须拿一份可写的深拷贝
    drawOverlay(debug, msg->header, candidates);
    publishDebug(debug, msg->header);
  }

  bool shouldPublishDebug(const ros::Time& stamp) {
    if (debug_publish_rate_ <= 0.0) return true;
    if (stamp.isZero()) return true;

    // bag 循环回放时 stamp 会倒退，必须重置，否则会一直不发布。
    if (last_debug_stamp_.isZero() || stamp < last_debug_stamp_) {
      last_debug_stamp_ = stamp;
      return true;
    }
    const double min_dt = 1.0 / debug_publish_rate_;
    if ((stamp - last_debug_stamp_).toSec() >= min_dt) {
      last_debug_stamp_ = stamp;
      return true;
    }
    return false;
  }

  static void putText(cv::Mat& image, const std::string& text, const cv::Point& org,
                      double scale, const cv::Scalar& color) {
    // 先画黑色粗描边，再画彩色细字，暗背景下也能看清。
    cv::putText(image, text, org, cv::FONT_HERSHEY_SIMPLEX, scale,
                cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
    cv::putText(image, text, org, cv::FONT_HERSHEY_SIMPLEX, scale, color, 1, cv::LINE_AA);
  }

  void drawOverlay(cv::Mat& image, const std_msgs::Header& header,
                   const std::vector<ArmorCandidate>& candidates) {
    // 每块板用不同颜色：红板红框，蓝板蓝框。
    for (size_t i = 0; i < candidates.size(); ++i) {
      const ArmorCandidate& armor = candidates[i];
      const cv::Scalar color = armor.is_red ? cv::Scalar(0, 0, 255) : cv::Scalar(255, 0, 0);

      // 1) 画两根灯条的轮廓，方便看配对依据
      cv::drawContours(image, std::vector<std::vector<cv::Point>>{armor.left_bar.contour},
                       -1, color, 1, cv::LINE_AA);
      cv::drawContours(image, std::vector<std::vector<cv::Point>>{armor.right_bar.contour},
                       -1, color, 1, cv::LINE_AA);

      // 2) 画装甲板四边形
      std::vector<cv::Point> corners;
      corners.reserve(4);
      for (int k = 0; k < 4; ++k) {
        corners.emplace_back(cvRound(armor.corners[k].x), cvRound(armor.corners[k].y));
      }
      for (int k = 0; k < 4; ++k) {
        cv::line(image, corners[k], corners[(k + 1) % 4], color, 2, cv::LINE_AA);
      }

      // 3) 顶点编号：固定 TL->TR->BR->BL，后续 PnP 会复用这个顺序
      for (int k = 0; k < 4; ++k) {
        cv::circle(image, corners[k], 3, cv::Scalar(0, 255, 255), -1, cv::LINE_AA);
        putText(image, std::to_string(k), corners[k] + cv::Point(4, -4), 0.5,
                cv::Scalar(0, 255, 255));
      }

      // 4) 左上角文字：帧内 ID、颜色、大小、间距比
      std::ostringstream label;
      label << "id=" << i << (armor.is_red ? " RED" : " BLUE")
            << (armor.is_large ? " LARGE" : " SMALL")
            << " r=" << std::fixed << std::setprecision(2) << armor.gap_ratio;
      int text_y = armor.bbox.y - 8;
      if (text_y < 18) text_y = armor.bbox.y + armor.bbox.height + 20;
      putText(image, label.str(), cv::Point(armor.bbox.x, text_y), 0.6, color);
    }

    // 5) 左上角状态：本帧检测数 + 图像时间戳
    std::ostringstream status;
    status << "detections=" << candidates.size() << "  frame=" << header.frame_id
           << "  stamp=" << std::fixed << std::setprecision(3) << header.stamp.toSec();
    putText(image, status.str(), cv::Point(20, 30), 0.7, cv::Scalar(0, 255, 0));

    // 6) 左下角：相机内参（证明 camera_info 已缓存，Phase 3 会真正用它）
    sensor_msgs::CameraInfo info;
    bool has_info = false;
    {
      std::lock_guard<std::mutex> lock(camera_info_mutex_);
      info = camera_info_;
      has_info = has_camera_info_;
    }
    if (draw_camera_info_ && has_info) {
      std::ostringstream cam;
      cam << "camera_info " << info.width << "x" << info.height << " fx=" << std::fixed
          << std::setprecision(1) << info.K[0] << " fy=" << info.K[4] << " cx=" << info.K[2]
          << " cy=" << info.K[5];
      putText(image, cam.str(), cv::Point(20, image.rows - 24), 0.6, cv::Scalar(0, 255, 0));
    }
  }

  void publishDebug(const cv::Mat& image, const std_msgs::Header& header) {
    // 沿用输入图像的 header：stamp 和 frame_id 都不许换。
    cv_bridge::CvImage out(header, "bgr8", image);
    debug_pub_.publish(out.toImageMsg());
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport it_;
  dynamic_reconfigure::Server<ft_detector::ArmorDetectorConfig> dyn_server_;

  image_transport::Subscriber image_sub_;
  ros::Subscriber camera_info_sub_;
  ros::Publisher debug_pub_;

  ArmorDetector detector_;

  std::string image_topic_;
  std::string camera_info_topic_;
  std::string debug_image_topic_;
  int queue_size_ = 2;
  double debug_publish_rate_ = 15.0;
  bool draw_camera_info_ = true;

  std::mutex camera_info_mutex_;
  sensor_msgs::CameraInfo camera_info_;
  bool has_camera_info_ = false;
  bool camera_info_logged_ = false;

  ros::Time last_debug_stamp_;
  uint64_t frame_count_ = 0;
};

}  // namespace ft_detector

int main(int argc, char** argv) {
  ros::init(argc, argv, "ft_detector");
  ft_detector::DetectorNode node;
  ros::spin();
  return 0;
}
