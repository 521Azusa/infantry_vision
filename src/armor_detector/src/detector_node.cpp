// armor_detector/detector_node.cpp
// 装甲板检测节点 armor_detector:
//   订阅 /image_raw (BGR8, SensorDataQoS), /camera_info (持续订阅, 内参变化时重建 PnP),
//        /gimbal_state (detect_color 敌方颜色)
//   发布 /detector/armors (Armors, header.stamp = 图像时间戳),
//        /detector/debug_image (debug=true 时)
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "armor_detector/detector.hpp"
#include "armor_detector/pnp_solver.hpp"
#include "infantry_interfaces/msg/armors.hpp"
#include "infantry_interfaces/msg/gimbal_state.hpp"

namespace armor_detector
{

class ArmorDetectorNode : public rclcpp::Node
{
public:
  ArmorDetectorNode()
  : Node("armor_detector")
  {
    // ---------- 参数声明 (全部带默认值, 显式配置见 infantry_bringup/config/detector.yaml) ----------
    Detector::Options opt;
    opt.use_yolo = declare_parameter<bool>("use_yolo", true);
    opt.model_path = declare_parameter<std::string>("model_path", "");
    opt.conf_thres = declare_parameter<double>("conf_thres", 0.25);
    opt.nms_thres = declare_parameter<double>("nms_thres", 0.45);
    opt.binary_thres = declare_parameter<int>("binary_thres", 80);
    opt.classifier_model_path = declare_parameter<std::string>("classifier_model_path", "");
    opt.classifier_thres = declare_parameter<double>("classifier_thres", 0.7);
    opt.light.min_ratio = declare_parameter<double>("light.min_ratio", 0.04);
    opt.light.max_ratio = declare_parameter<double>("light.max_ratio", 0.4);
    opt.light.max_angle = declare_parameter<double>("light.max_angle", 40.0);
    opt.armor.min_light_ratio = declare_parameter<double>("armor.min_light_ratio", 0.7);
    opt.armor.center_dist_min = declare_parameter<double>("armor.center_dist_min", 0.8);
    opt.armor.center_dist_max = declare_parameter<double>("armor.center_dist_max", 4.5);
    opt.armor.center_dist_mid = declare_parameter<double>("armor.center_dist_mid", 3.2);
    opt.armor.max_tilt_diff = declare_parameter<double>("armor.max_tilt_diff", 20.0);
    opt.armor.max_rect_diff = declare_parameter<double>("armor.max_rect_diff", 0.5);
    opt.armor.max_angle = declare_parameter<double>("armor.max_angle", 35.0);
    debug_ = declare_parameter<bool>("debug", false);
    opt.debug = debug_;

    // ---------- 检测器 ----------
    detector_ = std::make_unique<Detector>(opt);
    if (opt.use_yolo && !detector_->usingYolo()) {
      // 模型文件不存在/加载失败: 已自动回退传统路径
      RCLCPP_WARN(
        get_logger(),
        "YOLO 模型不可用 (model_path=\"%s\"), 已回退传统灯条路径", opt.model_path.c_str());
    } else if (detector_->usingYolo()) {
      RCLCPP_INFO(get_logger(), "检测路径: YOLO 融合 (粗定位 + 灯条 ROI 精修)");
    } else {
      RCLCPP_INFO(get_logger(), "检测路径: 传统灯条 (binary_thres=%d)", opt.binary_thres);
    }

    // ---------- 发布者 ----------
    armors_pub_ = create_publisher<infantry_interfaces::msg::Armors>(
      "/detector/armors", rclcpp::SensorDataQoS());
    if (debug_) {
      // 调试图也是图像, 用 SensorDataQoS
      debug_pub_ = image_transport::create_publisher(
        this, "/detector/debug_image", rmw_qos_profile_sensor_data);
    }

    // ---------- 订阅者 ----------
    // camera_info: 持续订阅, 内参/分辨率变化时重建 PnP.
    // (仿真界面可切分辨率, 实车换镜头/重标定同样会变; 一次性读取会在
    //  变化后继续用旧内参 → 系统性瞄准偏差: 1440→1280 主点差 80px ≈ 25cm@4m)
    cam_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera_info", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        const double fx = msg->k[0], fy = msg->k[4];
        const double cx = msg->k[2], cy = msg->k[5];
        const int width = static_cast<int>(msg->width);
        if (have_info_ && std::abs(fx - info_fx_) < 1e-6 &&
          std::abs(cx - info_cx_) < 1e-6 && width == info_width_)
        {
          return;  // 内参未变, 不重复重建
        }
        const cv::Mat k(3, 3, CV_64F, const_cast<double *>(msg->k.data()));
        const cv::Mat d(static_cast<int>(msg->d.size()), 1, CV_64F,
          const_cast<double *>(msg->d.data()));
        detector_->setCameraInfo(k, d);
        have_info_ = true;
        info_fx_ = fx;
        info_cx_ = cx;
        info_width_ = width;
        RCLCPP_INFO(
          get_logger(),
          "相机内参已更新 (fx=%.1f fy=%.1f cx=%.1f cy=%.1f, %ux%u), PnP 就绪",
          fx, fy, cx, cy, msg->width, msg->height);
      });

    // gimbal_state: 取 detect_color 敌方颜色 (0=红 1=蓝), 不用参数
    gimbal_sub_ = create_subscription<infantry_interfaces::msg::GimbalState>(
      "/gimbal_state", rclcpp::QoS(10),
      [this](infantry_interfaces::msg::GimbalState::ConstSharedPtr msg) {
        detector_->setDetectColor(static_cast<int>(msg->detect_color));
      });

    // 图像: SensorDataQoS
    img_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/image_raw", rclcpp::SensorDataQoS(),
      std::bind(&ArmorDetectorNode::imageCallback, this, std::placeholders::_1));
  }

private:
  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & img_msg)
  {
    // BGR8 (全仓库统一)
    cv::Mat img;
    try {
      img = cv_bridge::toCvShare(img_msg, "bgr8")->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge 转换失败: %s", e.what());
      return;
    }

    cv::Mat debug_img;
    cv::Mat * debug_ptr = debug_ ? &debug_img : nullptr;
    const std::vector<Armor> armors = detector_->detect(img, debug_ptr);

    // 尚未获得 camera_info: 无内参无法 PnP, 暂不发布 (pose 无意义)
    if (!detector_->cameraReady()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "等待 /camera_info, 暂不发布 /detector/armors");
      return;
    }

    // ---------- 组装 Armors 消息 ----------
    infantry_interfaces::msg::Armors armors_msg;
    armors_msg.header = img_msg->header;  // header.stamp = 图像时间戳

    for (const auto & armor : armors) {
      if (!armor.pose_valid) {
        continue;  // PnP 失败的不发布
      }
      infantry_interfaces::msg::Armor msg;
      msg.number = armor.number;
      msg.type = static_cast<uint8_t>(armor.type);            // 0=小 1=大
      msg.color = static_cast<uint8_t>(armor.color);          // 0=蓝 1=红
      msg.pose.position.x = armor.tvec.at<double>(0);
      msg.pose.position.y = armor.tvec.at<double>(1);
      msg.pose.position.z = armor.tvec.at<double>(2);
      msg.pose.orientation = PnPSolver::rvecToQuaternion(armor.rvec);
      msg.distance_to_image_center = static_cast<float>(armor.distance_to_center);
      msg.light_loss = armor.light_loss;
      armors_msg.armors.push_back(msg);
    }
    armors_pub_->publish(armors_msg);

    // ---------- 调试图 ----------
    if (debug_ && !debug_img.empty()) {
      // 帧延迟
      const double latency_ms =
        (now() - rclcpp::Time(img_msg->header.stamp)).seconds() * 1000.0;
      char buf[64];
      std::snprintf(buf, sizeof(buf), "%.1fms n=%zu", latency_ms, armors_msg.armors.size());
      cv::putText(
        debug_img, buf, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8,
        cv::Scalar(0, 255, 0), 2);
      debug_pub_.publish(*cv_bridge::CvImage(img_msg->header, "bgr8", debug_img).toImageMsg());
    }
  }

  std::unique_ptr<Detector> detector_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  bool have_info_{false};
  double info_fx_{0.0};
  double info_cx_{0.0};
  int info_width_{0};
  rclcpp::Subscription<infantry_interfaces::msg::GimbalState>::SharedPtr gimbal_sub_;

  rclcpp::Publisher<infantry_interfaces::msg::Armors>::SharedPtr armors_pub_;
  image_transport::Publisher debug_pub_;

  bool debug_{false};
};

}  // namespace armor_detector

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<armor_detector::ArmorDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
