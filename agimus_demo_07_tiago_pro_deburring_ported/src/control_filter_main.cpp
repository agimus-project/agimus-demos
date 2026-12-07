#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "agimus_demo_07_tiago_pro_deburring_ported/control_filter.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  // The filter loop runs in its own (real time) thread, the executor only
  // serves the raw command subscription and the statistics timer.
  auto node = std::make_shared<
      agimus_demo_07_tiago_pro_deburring_ported::ControlFilterNode>();
  rclcpp::spin(node);
  // Joins the loop thread before the context is destroyed.
  node.reset();
  rclcpp::shutdown();
  return 0;
}
