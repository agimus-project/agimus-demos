#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "agimus_demo_07_tiago_pro_deburring_ported/force_sensor_filter.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<
      agimus_demo_07_tiago_pro_deburring_ported::ForceSensorFilterNode>();
  // ~/calibrate waits for the wrench callback, which needs a second thread.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                    2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
