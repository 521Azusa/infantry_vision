// 火控节点入口
#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "fire_control/fire_control.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<fire_control::FireControlNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
