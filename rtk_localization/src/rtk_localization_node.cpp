#include <memory>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("rtk_localization");
  RCLCPP_INFO(node->get_logger(), "rtk_localization skeleton ready");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
