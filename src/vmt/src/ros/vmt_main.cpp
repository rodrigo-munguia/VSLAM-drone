// vmt_node executable (VMT-IMPL-A7a). Single-threaded executor.

#include "ros/vmt_node.hpp"

#include <rclcpp/rclcpp.hpp>

#include <exception>
#include <iostream>
#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    auto node = std::make_shared<vmt::VmtNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & e) {
    std::cerr << "vmt_node: fatal: " << e.what() << std::endl;
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
