#include <rclcpp/rclcpp.hpp>
#include "valhalla_wayfarer/wayfarer_node.hpp"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<valhalla_wayfarer::WayfarerNode>());
  rclcpp::shutdown();
  return 0;
}