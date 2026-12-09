// energy_buff/buff_node.cpp
// 能量机关检测节点 energy_buff
// 订阅: /image_raw (图像), /camera_info (内参, 预留去畸变), /gimbal_state (detect_color 等)
// 发布: /buff_target (BuffTarget, header.stamp = 图像时间戳), /buff_debug_image (debug=true 时)
#include <memory>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.hpp>
#include <infantry_interfaces/msg/gimbal_state.hpp>
#include <infantry_interfaces/msg/buff_target.hpp>
#include <opencv2/core.hpp>

#include "energy_buff/buff_detector.hpp"

namespace energy_buff
{

class BuffNode : public rclcpp::Node
{
public:
  BuffNode()
  : Node("energy_buff")
  {
    // ---- 参数声明 (默认值与 buff.yaml 保持一致) ----
    params_.binary_thres = declare_parameter<int>("binary_thres", 200);
    params_.min_area = declare_parameter<double>("min_area", 50.0);
    params_.max_area = declare_parameter<double>("max_area", 20000.0);
    params_.min_aspect = declare_parameter<double>("min_aspect", 3.0);
    params_.max_aspect = declare_parameter<double>("max_aspect", 15.0);
    params_.buff_mode = declare_parameter<int>("buff_mode", 0);
    params_.hit_offset_ratio = declare_parameter<double>("hit_offset_ratio", 0.35);
    params_.confidence_area_ref = declare_parameter<double>("confidence_area_ref", 2000.0);
    params_.debug = declare_parameter<bool>("debug", false);

    detector_ = std::make_unique<BuffDetector>(params_);

    // 图像/检测结果用 SensorDataQoS, 其余默认 QoS (见 docs/architecture.md §2)
    sub_image_ = create_subscription<sensor_msgs::msg::Image>(
      "/image_raw", rclcpp::SensorDataQoS(),
      std::bind(&BuffNode::imageCallback, this, std::placeholders::_1));

    sub_camera_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera_info", rclcpp::SensorDataQoS(),
      std::bind(&BuffNode::cameraInfoCallback, this, std::placeholders::_1));

    sub_gimbal_ = create_subscription<infantry_interfaces::msg::GimbalState>(
      "/gimbal_state", rclcpp::QoS(10),
      std::bind(&BuffNode::gimbalCallback, this, std::placeholders::_1));

    pub_target_ = create_publisher<infantry_interfaces::msg::BuffTarget>(
      "/buff_target", rclcpp::SensorDataQoS());

    pub_debug_image_ = create_publisher<sensor_msgs::msg::Image>(
      "/buff_debug_image", rclcpp::SensorDataQoS());

    RCLCPP_INFO(
      get_logger(),
      "energy_buff 就绪: thres=%d mode=%d offset_ratio=%.2f debug=%s",
      params_.binary_thres, params_.buff_mode, params_.hit_offset_ratio,
      params_.debug ? "true" : "false");
  }

private:
  // 内参回调: 模板暂直接使用像素坐标, 仅保存内参供后续去畸变/像素→角度使用
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_camera_info_) {
      camera_matrix_ = cv::Mat(3, 3, CV_64F, const_cast<double *>(msg->k.data())).clone();
      dist_coeffs_ = cv::Mat(1, static_cast<int>(msg->d.size()), CV_64F);
      for (size_t i = 0; i < msg->d.size(); ++i) {
        dist_coeffs_.at<double>(0, static_cast<int>(i)) = msg->d[i];
      }
      has_camera_info_ = true;
      // 扩展点: 需要时用 cv::undistortPoints 将 hit_point 去畸变后再给 fire_control
      RCLCPP_INFO_ONCE(get_logger(), "已收到 camera_info (内参已缓存, 模板暂不做去畸变)");
    }
  }

  // 云台状态回调: detect_color 0=红 1=蓝 —— 能量机关为中立灰色, 按灰度处理即可 (见 README)
  void gimbalCallback(const infantry_interfaces::msg::GimbalState::ConstSharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    detect_color_ = msg->detect_color;
    control_mode_ = msg->control_mode;
  }

  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    // BGR8 (全仓库统一, cv_bridge 兼容; mono8 输入会被自动转换)
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge 转换失败: %s", e.what());
      return;
    }

    cv::Mat debug_img;
    cv::Mat * debug_ptr = params_.debug ? &debug_img : nullptr;
    const BuffResult result = detector_->detect(cv_ptr->image, debug_ptr);

    // ---- 连续丢帧计数: 连续 30 帧无有效检测 → valid=false ----
    // 有检测 → 记录结果并清零计数; 无检测 → 计数+1, 30 帧内沿用上次结果, 超时置无效
    if (result.valid) {
      std::lock_guard<std::mutex> lock(mutex_);
      last_result_ = result;
      has_last_ = true;
      miss_count_ = 0;
    } else {
      std::lock_guard<std::mutex> lock(mutex_);
      if (miss_count_ < miss_limit_) {
        ++miss_count_;
      }
    }

    // ---- 组装 BuffTarget: header.stamp = 图像时间戳 ----
    infantry_interfaces::msg::BuffTarget out;
    out.header = msg->header;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const bool alive = has_last_ && miss_count_ < miss_limit_;
      out.valid = alive;
      if (alive) {
        out.buff_type = static_cast<uint8_t>(last_result_.buff_type);
        out.hit_point_x = last_result_.hit_x;
        out.hit_point_y = last_result_.hit_y;
        out.confidence = last_result_.confidence;
      } else {
        out.buff_type = 0;
        out.hit_point_x = 0.f;
        out.hit_point_y = 0.f;
        out.confidence = 0.f;
      }
    }
    pub_target_->publish(out);

    // ---- 调试图发布 (与图像同时间戳) ----
    if (params_.debug && debug_ptr != nullptr && !debug_img.empty()) {
      cv_bridge::CvImage dbg(
        msg->header, sensor_msgs::image_encodings::BGR8, debug_img);
      pub_debug_image_->publish(*dbg.toImageMsg());
    }
  }

  // 参数
  BuffParams params_;
  std::unique_ptr<BuffDetector> detector_;

  // 丢帧计数 (连续 30 帧无有效检测 → valid=false)
  static constexpr int miss_limit_ = 30;
  int miss_count_{0};
  bool has_last_{false};
  BuffResult last_result_;

  // 云台/相机状态缓存
  std::mutex mutex_;
  uint8_t detect_color_{0};   // 0=红 1=蓝 (能量机关灰度处理, 仅记录)
  uint8_t control_mode_{0};
  bool has_camera_info_{false};
  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;

  // 话题
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_camera_info_;
  rclcpp::Subscription<infantry_interfaces::msg::GimbalState>::SharedPtr sub_gimbal_;
  rclcpp::Publisher<infantry_interfaces::msg::BuffTarget>::SharedPtr pub_target_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_image_;
};

}  // namespace energy_buff

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<energy_buff::BuffNode>());
  rclcpp::shutdown();
  return 0;
}
