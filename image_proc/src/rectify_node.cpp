#include <rclcpp/rclcpp.hpp>
#include <memory>
#include "image_proc/rectify.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<image_proc::RectifyNode>(rclcpp::NodeOptions());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}