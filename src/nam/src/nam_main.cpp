// nam_node executable (NAM-A2a.6c). Single-threaded executor on purpose:
// NavigationLifecycle is not thread-safe and all callbacks share one
// mutually-exclusive callback group.

#include "nam_node.hpp"

#include <rclcpp/rclcpp.hpp>

#include <exception>
#include <iostream>
#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    auto node = std::make_shared<nam::NamNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & e) {
    std::cerr << "nam_node: fatal: " << e.what() << std::endl;
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
