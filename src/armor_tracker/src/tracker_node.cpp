// tracker_node.cpp
// armor_tracker 节点: 订阅 /detector/armors + /gimbal_state, TF 转 odom 后观测,
// 输出 /tracker/target (Target), debug 时输出 /tracker/marker, 服务 /tracker/reset
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "infantry_interfaces/msg/armors.hpp"
#include "infantry_interfaces/msg/gimbal_state.hpp"
#include "infantry_interfaces/msg/target.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "armor_tracker/tracker.hpp"

namespace armor_tracker
{

using armor_tracker::ArmorObservation;
using armor_tracker::Tracker;
using armor_tracker::TrackerOutput;
using armor_tracker::TrackerParams;
using Armors = infantry_interfaces::msg::Armors;
using GimbalState = infantry_interfaces::msg::GimbalState;
using Target = infantry_interfaces::msg::Target;
using Trigger = std_srvs::srv::Trigger;
using MarkerArray = visualization_msgs::msg::MarkerArray;

class ArmorTrackerNode : public rclcpp::Node
{
public:
  ArmorTrackerNode()
  : Node("armor_tracker")
  {
    // ---- 参数声明 (默认值与 tracker.yaml 保持一致) ----
    target_frame_ = declare_parameter<std::string>("target_frame", "odom");
    camera_frame_ = declare_parameter<std::string>("camera_frame", "camera_optical_frame");
    debug_ = declare_parameter<bool>("debug", false);

    TrackerParams tp;
    tp.max_match_distance = declare_parameter<double>("max_match_distance", 0.5);
    tp.max_match_yaw_diff = declare_parameter<double>("max_match_yaw_diff", 1.0);
    tp.tracking_thres = declare_parameter<int>("tracking_thres", 5);
    tp.lost_time_thres = declare_parameter<double>("lost_time_thres", 1.0);
    tp.max_armor_distance = declare_parameter<double>("max_armor_distance", 10.0);
    tp.ekf.sigma2_q_xyz = declare_parameter<double>("ekf.sigma2_q_xyz", 0.05);
    tp.ekf.sigma2_q_yaw = declare_parameter<double>("ekf.sigma2_q_yaw", 5.0);
    tp.ekf.sigma2_q_r = declare_parameter<double>("ekf.sigma2_q_r", 80.0);
    tp.ekf.r_xyz_factor = declare_parameter<double>("ekf.r_xyz_factor", 4e-4);
    tp.ekf.r_yaw = declare_parameter<double>("ekf.r_yaw", 5e-3);
    tp.radius_init = declare_parameter<double>("radius.init", 0.26);
    tp.radius_min = declare_parameter<double>("radius.min", 0.12);
    tp.radius_max = declare_parameter<double>("radius.max", 0.40);

    tracker_ = std::make_unique<Tracker>(tp);

    // ---- TF ----
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    // ---- 订阅 / 发布 / 服务 ----
    armors_sub_ = create_subscription<Armors>(
      "/detector/armors", rclcpp::SensorDataQoS(),
      std::bind(&ArmorTrackerNode::armorsCallback, this, std::placeholders::_1));
    gimbal_sub_ = create_subscription<GimbalState>(
      "/gimbal_state", rclcpp::QoS(10),
      [this](const GimbalState::SharedPtr msg) { gimbal_state_ = msg; });
    target_pub_ = create_publisher<Target>("/tracker/target", 10);
    marker_pub_ = create_publisher<MarkerArray>("/tracker/marker", 10);
    reset_srv_ = create_service<Trigger>(
      "/tracker/reset",
      std::bind(&ArmorTrackerNode::resetCallback, this,
        std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(get_logger(), "armor_tracker 已启动: %s -> %s",
      camera_frame_.c_str(), target_frame_.c_str());
  }

private:
  // /detector/armors 回调: TF 转 odom -> 观测 -> 发布
  void armorsCallback(const Armors::SharedPtr msg)
  {
    const double stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
    std::vector<ArmorObservation> observations;

    if (!msg->armors.empty()) {
      // 等待 camera_optical_frame -> odom 变换, 超时 0.1s 丢帧并 WARN
      geometry_msgs::msg::TransformStamped cam_to_odom;
      try {
        cam_to_odom = tf_buffer_->lookupTransform(
          target_frame_, camera_frame_, msg->header.stamp,
          rclcpp::Duration::from_seconds(0.1));
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(
          get_logger(), "TF %s->%s 超时(0.1s), 丢弃本帧: %s",
          camera_frame_.c_str(), target_frame_.c_str(), ex.what());
        return;
      }

      observations.reserve(msg->armors.size());
      for (const auto & armor : msg->armors) {
        ArmorObservation obs;
        if (!convertArmor(armor, cam_to_odom, stamp_sec, obs)) {
          continue;  // 法线退化等异常观测, 跳过
        }
        observations.push_back(obs);
      }
    }

    // 推进跟踪器 (空帧同样输入, 用于状态机丢失分支)
    const TrackerOutput out = tracker_->process(observations, stamp_sec);

    if (out.has_track) {
      publishTarget(out, msg->header.stamp);
    }
    if (debug_) {
      publishMarkers(out, msg->header.stamp);
    }
  }

  // 单块装甲: 相机系 pose -> odom 系观测 (位置 + 由板面法线解算的 yaw)
  bool convertArmor(
    const infantry_interfaces::msg::Armor & armor,
    const geometry_msgs::msg::TransformStamped & cam_to_odom,
    double stamp_sec, ArmorObservation & obs) const
  {
    (void)stamp_sec;
    geometry_msgs::msg::PoseStamped in;
    in.header.frame_id = camera_frame_;
    in.pose = armor.pose;
    geometry_msgs::msg::PoseStamped out;
    tf2::doTransform(in, out, cam_to_odom);

    obs.xa = out.pose.position.x;
    obs.ya = out.pose.position.y;
    obs.za = out.pose.position.z;

    // 板面法线 = 物体系 z 轴 (装甲 3D 模型 x,y 在板面内) 变换到 odom 后的 xy 分量。
    // 观测模型 xa = xc - r*cos(yaw) 要求 (cos yaw, sin yaw) = -法线,
    // 即 yaw = 车心指向当前装甲的反方向。
    // (若实车检测器模型点绕序使 z 轴朝车体内侧, 此处 atan2 反号即可, 见 README)
    tf2::Quaternion q;
    tf2::fromMsg(out.pose.orientation, q);
    const tf2::Vector3 normal = tf2::quatRotate(q, tf2::Vector3(0.0, 0.0, 1.0));
    const double n_xy = std::hypot(normal.x(), normal.y());
    if (n_xy < 1e-6) {
      RCLCPP_WARN(get_logger(), "装甲板法线接近竖直, 丢弃该观测");
      return false;
    }
    obs.yaw = std::atan2(-normal.y(), -normal.x());

    obs.number = armor.number;
    obs.type = armor.type;
    obs.dist_to_image_center = armor.distance_to_image_center;
    return true;
  }

  // 发布 /tracker/target (header.stamp = 输入装甲帧时间戳)
  void publishTarget(
    const TrackerOutput & out, const builtin_interfaces::msg::Time & stamp)
  {
    Target msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = target_frame_;
    msg.tracking = out.tracking;
    msg.id = out.id;
    msg.armors_num = out.armors_num;
    msg.position.x = out.x;
    msg.position.y = out.y;
    msg.position.z = out.z;
    msg.velocity.x = out.vx;
    msg.velocity.y = out.vy;
    msg.velocity.z = out.vz;
    msg.yaw = static_cast<float>(out.yaw);    // 连续化车体朝向
    msg.v_yaw = static_cast<float>(out.v_yaw);  // 反陀螺用角速度
    msg.radius_1 = static_cast<float>(out.radius_1);
    msg.radius_2 = static_cast<float>(out.radius_2);
    msg.dz = static_cast<float>(out.dz);
    target_pub_->publish(msg);
  }

  // debug: 车心点 + 当前装甲板朝向箭头 + 预测装甲位置圆
  void publishMarkers(
    const TrackerOutput & out, const builtin_interfaces::msg::Time & stamp)
  {
    MarkerArray arr;

    if (!out.has_track) {
      // 目标丢失: 清除全部 marker
      visualization_msgs::msg::Marker clear;
      clear.action = visualization_msgs::msg::Marker::DELETEALL;
      arr.markers.push_back(clear);
      marker_pub_->publish(arr);
      return;
    }

    const auto make_base = [&](const std::string & ns, int id, int type) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = target_frame_;
      m.header.stamp = stamp;
      m.ns = ns;
      m.id = id;
      m.type = type;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.lifetime = rclcpp::Duration(0, 0);  // 不自动过期, 有删除逻辑
      return m;
    };

    // 1) 车体中心点
    {
      auto m = make_base("car_center", 0, visualization_msgs::msg::Marker::SPHERE);
      m.pose.position.x = out.x;
      m.pose.position.y = out.y;
      m.pose.position.z = out.z;
      m.scale.x = m.scale.y = m.scale.z = 0.12;
      m.color.r = 0.1f;
      m.color.g = 1.0f;
      m.color.b = 0.1f;
      m.color.a = 1.0f;
      arr.markers.push_back(m);
    }

    // 2) 当前装甲板朝向箭头: 车心 -> 当前装甲 (方向 (-cos yaw, -sin yaw), 长 r)
    {
      auto m = make_base("armor_dir", 1, visualization_msgs::msg::Marker::ARROW);
      geometry_msgs::msg::Point p0, p1;
      p0.x = out.x;
      p0.y = out.y;
      p0.z = out.z;
      p1.x = out.x - out.radius_1 * std::cos(out.yaw);
      p1.y = out.y - out.radius_1 * std::sin(out.yaw);
      p1.z = out.z;
      m.points.push_back(p0);
      m.points.push_back(p1);
      m.scale.x = 0.04;  // 箭杆直径
      m.scale.y = 0.08;  // 箭头直径
      m.color.r = 1.0f;
      m.color.g = 0.6f;
      m.color.b = 0.0f;
      m.color.a = 1.0f;
      arr.markers.push_back(m);
    }

    // 3) 预测装甲位置圆 (水平面内)
    {
      auto m = make_base("armor_pred", 2, visualization_msgs::msg::Marker::LINE_STRIP);
      const double px = out.x - out.radius_1 * std::cos(out.yaw);
      const double py = out.y - out.radius_1 * std::sin(out.yaw);
      const double radius = 0.10;
      constexpr int kSegments = 32;
      m.points.reserve(kSegments + 1);
      for (int i = 0; i <= kSegments; ++i) {
        const double a = 2.0 * M_PI * i / kSegments;
        geometry_msgs::msg::Point p;
        p.x = px + radius * std::cos(a);
        p.y = py + radius * std::sin(a);
        p.z = out.z;
        m.points.push_back(p);
      }
      m.scale.x = 0.02;  // 线宽
      m.color.r = 0.2f;
      m.color.g = 0.4f;
      m.color.b = 1.0f;
      m.color.a = 1.0f;
      arr.markers.push_back(m);
    }

    marker_pub_->publish(arr);
  }

  // /tracker/reset: 清空跟踪状态
  void resetCallback(
    const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res)
  {
    tracker_->reset();
    res->success = true;
    res->message = "armor_tracker state cleared";
    RCLCPP_INFO(get_logger(), "tracker 状态已清空");
  }

  // 参数
  std::string target_frame_;
  std::string camera_frame_;
  bool debug_ = false;

  // 核心
  std::unique_ptr<Tracker> tracker_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  // 最新云台状态 (同步用, 主跟踪逻辑走 TF)
  GimbalState::SharedPtr gimbal_state_;

  // 接口
  rclcpp::Subscription<Armors>::SharedPtr armors_sub_;
  rclcpp::Subscription<GimbalState>::SharedPtr gimbal_sub_;
  rclcpp::Publisher<Target>::SharedPtr target_pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Service<Trigger>::SharedPtr reset_srv_;
};

}  // namespace armor_tracker

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<armor_tracker::ArmorTrackerNode>());
  rclcpp::shutdown();
  return 0;
}
