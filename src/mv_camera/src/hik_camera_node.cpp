// 海康工业相机 ROS2 驱动节点 camera_node
// 发布 /image_raw (BGR8, SensorDataQoS) 与 /camera_info，时间戳取"拿到帧时的主机时间"
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <camera_info_manager/camera_info_manager.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "hik_camera.hpp"

namespace mv_camera
{

class CameraNode : public rclcpp::Node
{
public:
  CameraNode();
  ~CameraNode() override;

private:
  /// 运行时参数回调：曝光 / 增益 实时下发到相机，其余参数需重启
  rcl_interfaces::msg::SetParametersResult onSetParameters(
    const std::vector<rclcpp::Parameter> & parameters);

  /// 取帧线程主循环
  void grabLoop();

  // ---------------- 参数 ----------------
  std::string device_sn_;
  int width_{1440};
  int height_{1080};
  double exposure_time_{3000.0};   // µs
  double gain_{0.0};               // dB
  double frame_rate_{50.0};        // Hz
  std::string pixel_format_;
  std::string camera_info_url_;
  std::string frame_id_;

  // ---------------- 组件 ----------------
  std::unique_ptr<HikCamera> camera_;
  std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
  image_transport::CameraPublisher camera_pub_;

  std::thread grab_thread_;
  std::atomic<bool> running_{false};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

CameraNode::CameraNode()
: Node("camera_node")
{
  // ---------------------------------------------------------------
  // 1. 参数声明（默认值与 config/camera.yaml 中一一对应）
  // ---------------------------------------------------------------
  device_sn_ = declare_parameter<std::string>("device_sn", "");
  width_ = declare_parameter<int>("width", 1440);
  height_ = declare_parameter<int>("height", 1080);
  exposure_time_ = declare_parameter<double>("exposure_time", 3000.0);   // µs
  gain_ = declare_parameter<double>("gain", 0.0);                        // dB
  frame_rate_ = declare_parameter<double>("frame_rate", 50.0);           // Hz
  pixel_format_ = declare_parameter<std::string>("pixel_format", "bayer_rg8");
  camera_info_url_ = declare_parameter<std::string>(
    "camera_info_url", "package://mv_camera/config/camera_info.yaml");
  frame_id_ = declare_parameter<std::string>("frame_id", "camera_optical_frame");

  RCLCPP_INFO(
    get_logger(),
    "相机参数: device_sn=%s, 分辨率=%dx%d, 曝光=%.1fµs, 增益=%.2fdB, 帧率=%.1fHz, pixel_format=%s",
    device_sn_.empty() ? "(第一台)" : device_sn_.c_str(),
    width_, height_, exposure_time_, gain_, frame_rate_, pixel_format_.c_str());

  // ---------------------------------------------------------------
  // 2. 图像发布：image_transport 约定 /image_raw + 同命名空间下的 /camera_info
  // ---------------------------------------------------------------
  camera_pub_ = image_transport::create_camera_publisher(
    this, "image_raw", rmw_qos_profile_sensor_data);

  // ---------------------------------------------------------------
  // 3. 内参管理（camera_info_manager）
  // ---------------------------------------------------------------
  camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(
    this, "mv_camera", camera_info_url_);
  if (!camera_info_manager_->loadCameraInfo(camera_info_url_)) {
    RCLCPP_WARN(
      get_logger(), "加载内参失败: %s —— 将以占位内参发布，必须重新标定", camera_info_url_.c_str());
  } else {
    const auto info = camera_info_manager_->getCameraInfo();
    RCLCPP_INFO(
      get_logger(), "内参已加载: %s (%ux%u)",
      camera_info_url_.c_str(), info.width, info.height);
  }

  // ---------------------------------------------------------------
  // 4. 打开并配置相机
  // ---------------------------------------------------------------
  camera_ = std::make_unique<HikCamera>(get_logger());
  if (!camera_->open(device_sn_)) {
    RCLCPP_FATAL(get_logger(), "相机打开失败，节点退出");
    throw std::runtime_error("打开海康相机失败");
  }
  if (!camera_->configure(width_, height_, exposure_time_, gain_, frame_rate_, pixel_format_)) {
    RCLCPP_FATAL(get_logger(), "相机参数配置失败，节点退出");
    throw std::runtime_error("配置海康相机失败");
  }
  // 以相机实际生效的分辨率为准（后续与 image_raw 尺寸保持一致）
  width_ = camera_->width();
  height_ = camera_->height();

  if (!camera_->startGrabbing()) {
    RCLCPP_FATAL(get_logger(), "启动取流失败，节点退出");
    throw std::runtime_error("启动取流失败");
  }

  // ---------------------------------------------------------------
  // 5. 运行时动态参数回调（必须在 declare_parameter 全部完成之后注册，
  //    因为 Humble 中 declare_parameter 也会触发该回调）
  // ---------------------------------------------------------------
  param_cb_handle_ = add_on_set_parameters_callback(
    std::bind(&CameraNode::onSetParameters, this, std::placeholders::_1));

  // ---------------------------------------------------------------
  // 6. 启动取帧线程
  // ---------------------------------------------------------------
  running_ = true;
  grab_thread_ = std::thread(&CameraNode::grabLoop, this);

  RCLCPP_INFO(
    get_logger(), "camera_node 已启动: /image_raw (BGR8) + /camera_info, %dx%d @ %.0f fps",
    width_, height_, frame_rate_);
}

CameraNode::~CameraNode()
{
  // 先摘掉参数回调，避免析构期间被调用
  param_cb_handle_.reset();

  running_ = false;
  if (grab_thread_.joinable()) {
    grab_thread_.join();
  }

  if (camera_) {
    camera_->stopGrabbing();
    camera_->close();
  }
}

rcl_interfaces::msg::SetParametersResult CameraNode::onSetParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto & param : parameters) {
    const std::string & name = param.get_name();

    if (name == "exposure_time") {
      if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
        result.successful = false;
        result.reason = "exposure_time 必须是 double (µs)";
        return result;
      }
      const double value = param.as_double();
      if (!camera_ || !camera_->isOpened()) {
        result.successful = false;
        result.reason = "相机未打开，无法设置曝光";
        return result;
      }
      if (!camera_->setExposureTime(value)) {
        result.successful = false;
        result.reason = "设置曝光失败，已拒绝该参数";
        return result;
      }
      // setExposureTime 内部已打印"相机参数变化"日志
    } else if (name == "gain") {
      if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
        result.successful = false;
        result.reason = "gain 必须是 double (dB)";
        return result;
      }
      const double value = param.as_double();
      if (!camera_ || !camera_->isOpened()) {
        result.successful = false;
        result.reason = "相机未打开，无法设置增益";
        return result;
      }
      if (!camera_->setGain(value)) {
        result.successful = false;
        result.reason = "设置增益失败，已拒绝该参数";
        return result;
      }
    } else if (name == "frame_id") {
      if (param.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        result.successful = false;
        result.reason = "frame_id 必须是 string";
        return result;
      }
      frame_id_ = param.as_string();
      RCLCPP_INFO(get_logger(), "参数变化: frame_id = %s", frame_id_.c_str());
    } else if (
      name == "device_sn" || name == "width" || name == "height" ||
      name == "frame_rate" || name == "pixel_format" || name == "camera_info_url")
    {
      // 这些参数只在启动时作用，运行中修改会导致参数与相机实际状态不一致
      result.successful = false;
      result.reason = name + " 需要重启节点后才能生效";
      return result;
    }
    // 其它未知参数不做限制（遵循 rclcpp 建议）
  }

  return result;
}

void CameraNode::grabLoop()
{
  static constexpr int kMaxFailCount = 5;      // 连续失败上限
  static constexpr unsigned int kGrabTimeoutMs = 500;   // 单帧超时 ms

  int fail_count = 0;
  cv::Mat bgr;

  while (rclcpp::ok() && running_) {
    if (!camera_->grabBgr(bgr, kGrabTimeoutMs)) {
      ++fail_count;
      RCLCPP_WARN(get_logger(), "取帧失败 (%d/%d)", fail_count, kMaxFailCount);
      if (fail_count >= kMaxFailCount) {
        RCLCPP_FATAL(get_logger(), "连续 %d 次取帧失败，关闭节点", kMaxFailCount);
        rclcpp::shutdown();
        break;
      }
      // 防止相机已停止取流时出现空转
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }
    fail_count = 0;

    // 时间戳 = 拿到帧那一刻的主机时间
    const rclcpp::Time stamp = now();

    cv_bridge::CvImage cv_image;
    cv_image.header.stamp = stamp;
    cv_image.header.frame_id = frame_id_;
    cv_image.encoding = sensor_msgs::image_encodings::BGR8;
    cv_image.image = bgr;
    const sensor_msgs::msg::Image::SharedPtr image_msg = cv_image.toImageMsg();

    sensor_msgs::msg::CameraInfo camera_info = camera_info_manager_->getCameraInfo();
    camera_info.header.stamp = stamp;
    camera_info.header.frame_id = frame_id_;
    camera_info.width = static_cast<uint32_t>(bgr.cols);
    camera_info.height = static_cast<uint32_t>(bgr.rows);

    camera_pub_.publish(*image_msg, camera_info);
  }
}

}  // namespace mv_camera

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    auto node = std::make_shared<mv_camera::CameraNode>();
    rclcpp::spin(node);     // 取帧在独立线程进行，这里只跑 executor
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("camera_node"), "节点启动失败: %s", ex.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
