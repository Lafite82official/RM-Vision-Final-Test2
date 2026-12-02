// ft_detector_node —— 装甲板自瞄感知链路的“图像入口”。
//
// Phase 1 只做三件事：
//   1. 通过 image_transport 的 compressed 插件订阅压缩图像；
//   2. 用 cv_bridge 转成 cv::Mat（toCvShare 不深拷贝）；
//   3. 缓存最新 camera_info，并把原图 + 相机参数画到 /ft/debug/image。
//
// 这里刻意还没有任何装甲板识别逻辑：先把“图像能进来、时间戳和 frame_id 能传下去”
// 这条基础链路单独验证，后面加 HSV、PnP、跟踪时才有可靠的输入。

#include <ros/ros.h>

#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>

#include <image_transport/image_transport.h>
#include <image_transport/transport_hints.h>
#include <cv_bridge/cv_bridge.h>

#include <opencv2/opencv.hpp>

#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>

namespace ft_detector {

class DetectorNode {
 public:
  DetectorNode() : nh_(), pnh_("~"), it_(nh_) {
    // ---- 参数：话题名、队列、调试图频率全部从 YAML 读，不在代码里写死 ----
    pnh_.param<std::string>("image_topic", image_topic_, "/hk_camera/image_raw");
    pnh_.param<std::string>("camera_info_topic", camera_info_topic_, "/hk_camera/camera_info");
    pnh_.param<std::string>("debug_image_topic", debug_image_topic_, "/ft/debug/image");
    pnh_.param<int>("queue_size", queue_size_, 2);
    pnh_.param<double>("debug_publish_rate", debug_publish_rate_, 15.0);
    pnh_.param<bool>("draw_camera_info", draw_camera_info_, true);
    if (queue_size_ < 1) queue_size_ = 1;

    // camera_info 不保证每帧都有，缓存最新一份即可；检测时按图像帧去查。
    camera_info_sub_ = nh_.subscribe(camera_info_topic_, 1,
                                     &DetectorNode::cameraInfoCallback, this);

    // 关键点：base topic 是 /hk_camera/image_raw，compressed 插件会自动订阅
    // /hk_camera/image_raw/compressed。回调收到的是已经解压好的 sensor_msgs/Image，
    // 其 header（stamp/frame_id）会原样保留。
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
  // ---------------------------------------------------------------------------
  // camera_info 回调：只缓存，不做几何计算。
  // 内参 K、畸变 D、图像尺寸和 frame_id 都来自消息，绝不写死在代码/YAML 里。
  // ---------------------------------------------------------------------------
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

  // ---------------------------------------------------------------------------
  // 图像回调：Phase 1 的验证目标是“图像能显示 + camera_info 能收到”。
  // ---------------------------------------------------------------------------
  void imageCallback(const sensor_msgs::ImageConstPtr& msg) {
    // toCvShare 只做浅拷贝/引用，返回的 cv_ptr 只在本次回调内有效。
    // 后续真正做检测时，每一帧都会走这条路径。
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception& e) {
      ROS_ERROR_STREAM_THROTTLE(2.0, "cv_bridge exception: " << e.what());
      return;
    }

    ++frame_count_;

    // 调试图不需要 100 Hz 全发，按图像时间戳限频。
    // 注意：这里用 msg->header.stamp（图像时间戳），不是 ros::Time::now()。
    if (!shouldPublishDebug(msg->header.stamp)) return;

    cv::Mat debug = cv_ptr->image.clone();  // 只有限频后的帧才深拷贝
    drawOverlay(debug, msg->header.stamp, cv_ptr->image.cols, cv_ptr->image.rows);
    publishDebug(debug, msg->header);
  }

  bool shouldPublishDebug(const ros::Time& stamp) {
    if (debug_publish_rate_ <= 0.0) return true;  // <=0 表示每帧都发
    if (stamp.isZero()) return true;

    // bag 循环回放时时间戳会突然变小，必须重置，否则会一直不发布。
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

  void drawOverlay(cv::Mat& image, const ros::Time& stamp, int width, int height) {
    if (!draw_camera_info_) return;

    sensor_msgs::CameraInfo info;
    bool has_info = false;
    {
      std::lock_guard<std::mutex> lock(camera_info_mutex_);
      info = camera_info_;
      has_info = has_camera_info_;
    }

    std::ostringstream line1, line2, line3;
    line1 << "image " << width << "x" << height
          << "  stamp=" << std::fixed << std::setprecision(3) << stamp.toSec();
    if (has_info) {
      line2 << "camera_info " << info.width << "x" << info.height
            << "  frame=" << info.header.frame_id;
      line3 << std::fixed << std::setprecision(1)
            << "fx=" << info.K[0] << " fy=" << info.K[4]
            << " cx=" << info.K[2] << " cy=" << info.K[5];
    } else {
      line2 << "camera_info: waiting...";
    }

    const int y0 = 30;
    cv::putText(image, line1.str(), cv::Point(20, y0),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 0), 4);
    cv::putText(image, line1.str(), cv::Point(20, y0),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 1);
    if (has_info) {
      cv::putText(image, line2.str(), cv::Point(20, y0 + 32),
                  cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 0), 4);
      cv::putText(image, line2.str(), cv::Point(20, y0 + 32),
                  cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 1);
      cv::putText(image, line3.str(), cv::Point(20, y0 + 64),
                  cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 0), 4);
      cv::putText(image, line3.str(), cv::Point(20, y0 + 64),
                  cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 1);
    }

    std::ostringstream line4;
    line4 << "frames=" << frame_count_;
    cv::putText(image, line4.str(), cv::Point(20, image.rows - 24),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 0), 4);
    cv::putText(image, line4.str(), cv::Point(20, image.rows - 24),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 1);
  }

  void publishDebug(const cv::Mat& image, const std_msgs::Header& header) {
    // header 原样沿用图像时间戳和 frame_id，这是全链路的硬性约定。
    cv_bridge::CvImage out(header, "bgr8", image);
    debug_pub_.publish(out.toImageMsg());
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport it_;
  image_transport::Subscriber image_sub_;
  ros::Subscriber camera_info_sub_;
  ros::Publisher debug_pub_;

  // 参数
  std::string image_topic_;
  std::string camera_info_topic_;
  std::string debug_image_topic_;
  int queue_size_ = 2;
  double debug_publish_rate_ = 15.0;
  bool draw_camera_info_ = true;

  // camera_info 缓存
  std::mutex camera_info_mutex_;
  sensor_msgs::CameraInfo camera_info_;
  bool has_camera_info_ = false;
  bool camera_info_logged_ = false;

  // 调试图限频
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
