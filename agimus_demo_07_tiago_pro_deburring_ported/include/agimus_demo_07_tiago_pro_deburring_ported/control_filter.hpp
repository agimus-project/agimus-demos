#ifndef AGIMUS_DEMO_07_TIAGO_PRO_DEBURRING_PORTED__CONTROL_FILTER_HPP_
#define AGIMUS_DEMO_07_TIAGO_PRO_DEBURRING_PORTED__CONTROL_FILTER_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <linear_feedback_controller_msgs/msg/control.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <string>
#include <thread>
#include <vector>

#include "agimus_demo_07_tiago_pro_deburring_ported/control_filter_parameters.hpp"

namespace agimus_demo_07_tiago_pro_deburring_ported {

// Gain of the first order low-pass filter of libfranka
// (src/lowpass_filter.cpp, franka::lowpassFilter):
//   gain = Ts / (Ts + 1 / (2 pi fc))
// i.e. the backward Euler discretization of the RC filter 1 / (1 + s / wc).
double lowpass_gain(const double sample_time, const double cutoff_frequency);

// Same as franka::lowpassFilter:
//   y = gain * x + (1 - gain) * y_last
// Throws std::invalid_argument on the same inputs as libfranka.
double lowpass_filter(const double sample_time, const double x,
                      const double y_last, const double cutoff_frequency);

// Element-wise franka::lowpassFilter over a vector, y_last being the previous
// output. The first sample, or a sample of another size, initializes the
// filter (output = input). Does not allocate once primed with a given size.
class VectorLowpass {
 public:
  void reset() { primed_ = false; }
  // Filters x in place.
  void filter(const double gain, std::vector<double>& x);
  const std::vector<double>& last() const { return y_last_; }

 private:
  std::vector<double> y_last_;
  bool primed_ = false;
};

// Sits between the MPC (agimus_controller_node) and the LFC: subscribes to
// the raw MPC commands (`control_raw`), low-pass filters them at a fixed rate
// with the filter that libfranka applies to the commanded torques of the
// Panda, and publishes them to the LFC (`control`).
//
// The filter loop runs in its own thread, woken on absolute CLOCK_MONOTONIC
// deadlines, with a best effort real time configuration (see the `realtime`
// parameters): the machine has no PREEMPT_RT kernel, so this lowers the
// latency and jitter but gives no hard guarantee. The subscription runs in
// the executor thread and hands the raw commands over through a
// realtime_tools::RealtimeBuffer (the loop never blocks on it).
class ControlFilterNode : public rclcpp::Node {
 public:
  using Control = linear_feedback_controller_msgs::msg::Control;

  explicit ControlFilterNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~ControlFilterNode() override;

 private:
  struct RawCommand {
    Control msg;
    std::chrono::steady_clock::time_point received;
    bool valid = false;
  };

  void control_cb(const Control::SharedPtr msg);
  // One filter cycle. Called by the loop thread, or by the ROS timer with
  // use_sim_time. Does not log nor allocate in the steady state (the
  // publication goes through the middleware).
  void step(const std::chrono::steady_clock::time_point now);
  void realtime_loop();
  // Process wide settings (memory locking, CPU DMA latency), before the loop
  // thread is started.
  void configure_process();
  // Settings of the calling (loop) thread.
  void configure_loop_thread();
  void report_stats();

  control_filter::Params params_;
  double sample_time_ = 0.0;
  std::chrono::nanoseconds period_{0};
  double gain_ = 1.0;
  bool bypass_ = false;

  realtime_tools::RealtimeBuffer<RawCommand> raw_buffer_;
  Control out_;

  VectorLowpass feedforward_lp_;
  VectorLowpass feedback_gain_lp_;
  VectorLowpass position_lp_;
  VectorLowpass velocity_lp_;
  VectorLowpass wrench_lp_;
  std::vector<double> wrench_buf_;
  std::vector<std::string> joint_names_;
  std::vector<std::string> contact_names_;

  rclcpp::Subscription<Control>::SharedPtr control_sub_;
  rclcpp::Publisher<Control>::SharedPtr control_pub_;
  rclcpp::TimerBase::SharedPtr sim_timer_;
  rclcpp::TimerBase::SharedPtr stats_timer_;

  std::thread loop_thread_;
  std::atomic_bool running_{false};
  int cpu_dma_latency_fd_ = -1;

  // Loop state and timing, written by the loop, read by report_stats().
  std::atomic_bool has_input_{false};
  std::atomic_bool input_stale_{false};
  std::atomic<std::uint64_t> cycles_{0};
  std::atomic<std::uint64_t> overruns_{0};
  std::atomic<std::uint64_t> publish_errors_{0};
  std::atomic<std::int64_t> latency_sum_ns_{0};
  std::atomic<std::int64_t> latency_max_ns_{0};
  std::atomic<std::int64_t> exec_max_ns_{0};
};

}  // namespace agimus_demo_07_tiago_pro_deburring_ported

#endif  // AGIMUS_DEMO_07_TIAGO_PRO_DEBURRING_PORTED__CONTROL_FILTER_HPP_
