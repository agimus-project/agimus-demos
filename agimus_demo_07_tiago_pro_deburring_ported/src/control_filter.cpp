#include "agimus_demo_07_tiago_pro_deburring_ported/control_filter.hpp"

#include <fcntl.h>
#include <malloc.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <sys/utsname.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstring>
#include <ctime>
#include <realtime_tools/realtime_helpers.hpp>
#include <stdexcept>

namespace agimus_demo_07_tiago_pro_deburring_ported {

double lowpass_gain(const double sample_time, const double cutoff_frequency) {
  if (sample_time < 0 || !std::isfinite(sample_time)) {
    throw std::invalid_argument(
        "lowpass-filter: sample_time is negative, infinite or NaN.");
  }
  if (cutoff_frequency <= 0 || !std::isfinite(cutoff_frequency)) {
    throw std::invalid_argument(
        "lowpass-filter: cutoff_frequency is zero, negative, infinite or NaN.");
  }
  return sample_time / (sample_time + (1.0 / (2.0 * M_PI * cutoff_frequency)));
}

double lowpass_filter(const double sample_time, const double x,
                      const double y_last, const double cutoff_frequency) {
  const double gain = lowpass_gain(sample_time, cutoff_frequency);
  if (!std::isfinite(x) || !std::isfinite(y_last)) {
    throw std::invalid_argument(
        "lowpass-filter: current or past input value of the signal to be "
        "filtered is infinite or NaN.");
  }
  return gain * x + (1 - gain) * y_last;
}

void VectorLowpass::filter(const double gain, std::vector<double>& x) {
  if (!primed_ || y_last_.size() != x.size()) {
    y_last_ = x;
    primed_ = true;
    return;
  }
  for (std::size_t i = 0; i < x.size(); i++) {
    x[i] = gain * x[i] + (1.0 - gain) * y_last_[i];
    y_last_[i] = x[i];
  }
}

namespace {
using Contacts = std::vector<linear_feedback_controller_msgs::msg::Contact>;

bool all_finite(const std::vector<double>& v) {
  for (const double x : v) {
    if (!std::isfinite(x)) {
      return false;
    }
  }
  return true;
}

// `out` keeps its capacity: no allocation once sized.
void pack_wrenches(const Contacts& contacts, std::vector<double>& out) {
  out.resize(6 * contacts.size());
  for (std::size_t i = 0; i < contacts.size(); i++) {
    const auto& w = contacts[i].wrench;
    out[6 * i + 0] = w.force.x;
    out[6 * i + 1] = w.force.y;
    out[6 * i + 2] = w.force.z;
    out[6 * i + 3] = w.torque.x;
    out[6 * i + 4] = w.torque.y;
    out[6 * i + 5] = w.torque.z;
  }
}

void unpack_wrenches(const std::vector<double>& in, Contacts& contacts) {
  for (std::size_t i = 0; i < contacts.size(); i++) {
    auto& w = contacts[i].wrench;
    w.force.x = in[6 * i + 0];
    w.force.y = in[6 * i + 1];
    w.force.z = in[6 * i + 2];
    w.torque.x = in[6 * i + 3];
    w.torque.y = in[6 * i + 4];
    w.torque.z = in[6 * i + 5];
  }
}

bool same_contact_names(const Contacts& contacts,
                        const std::vector<std::string>& names) {
  if (contacts.size() != names.size()) {
    return false;
  }
  for (std::size_t i = 0; i < contacts.size(); i++) {
    if (contacts[i].name != names[i]) {
      return false;
    }
  }
  return true;
}

std::int64_t to_ns(const timespec& t) {
  return static_cast<std::int64_t>(t.tv_sec) * 1000000000LL + t.tv_nsec;
}

timespec from_ns(const std::int64_t ns) {
  timespec t;
  t.tv_sec = static_cast<time_t>(ns / 1000000000LL);
  t.tv_nsec = static_cast<long>(ns % 1000000000LL);
  return t;
}

std::int64_t monotonic_ns() {
  timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return to_ns(t);
}

void atomic_max(std::atomic<std::int64_t>& a, const std::int64_t v) {
  std::int64_t prev = a.load(std::memory_order_relaxed);
  while (prev < v &&
         !a.compare_exchange_weak(prev, v, std::memory_order_relaxed)) {
  }
}

// Touches the stack the loop may use, so that it is mapped (and locked with
// mlockall) before the loop starts.
__attribute__((noinline)) void prefault_stack() {
  constexpr std::size_t kSize = 256 * 1024;
  volatile unsigned char buffer[kSize];
  for (std::size_t i = 0; i < kSize; i += 4096) {
    buffer[i] = 0;
  }
}

std::string errno_str() { return std::strerror(errno); }
}  // namespace

ControlFilterNode::ControlFilterNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("control_filter", options) {
  const auto param_listener = std::make_shared<control_filter::ParamListener>(
      get_node_parameters_interface());
  params_ = param_listener->get_params();

  sample_time_ = 1.0 / params_.rate_hz;
  period_ = std::chrono::nanoseconds(
      static_cast<std::int64_t>(std::llround(1e9 * sample_time_)));
  gain_ = lowpass_gain(sample_time_, params_.cutoff_frequency_hz);
  bypass_ = params_.cutoff_frequency_hz >= params_.max_cutoff_frequency_hz;
  if (bypass_) {
    RCLCPP_WARN(get_logger(),
                "cutoff_frequency_hz (%.1f Hz) >= max_cutoff_frequency_hz "
                "(%.1f Hz): commands are passed through unfiltered.",
                params_.cutoff_frequency_hz, params_.max_cutoff_frequency_hz);
  } else {
    RCLCPP_INFO(get_logger(),
                "First order low-pass (franka::lowpassFilter) fc=%.1f Hz at "
                "%.1f Hz: gain=%.6f (time constant %.3f ms). Filtering "
                "feedforward=%d feedback_gain=%d initial_state=%d "
                "contact_wrench=%d.",
                params_.cutoff_frequency_hz, params_.rate_hz, gain_,
                1e3 / (2.0 * M_PI * params_.cutoff_frequency_hz),
                params_.filter.feedforward, params_.filter.feedback_gain,
                params_.filter.initial_state, params_.filter.contact_wrench);
  }

  // Same QoS as the publisher of agimus_controller_node and the subscriber
  // of the LFC.
  const auto qos = rclcpp::QoS(10).best_effort();
  control_sub_ = create_subscription<Control>(
      "control_raw", qos,
      [this](const Control::SharedPtr msg) { control_cb(msg); });
  control_pub_ = create_publisher<Control>("control", qos);

  const double stats_period =
      params_.realtime.stats_period > 0.0 ? params_.realtime.stats_period : 1.0;
  stats_timer_ = create_wall_timer(std::chrono::duration<double>(stats_period),
                                   [this]() { report_stats(); });

  if (get_parameter("use_sim_time").as_bool()) {
    // The simulation clock is not the wall clock: the loop follows /clock
    // through a ROS timer, without real time configuration.
    RCLCPP_INFO(get_logger(),
                "use_sim_time: filter loop on a ROS timer of the simulation "
                "clock, real time configuration skipped.");
    sim_timer_ = rclcpp::create_timer(
        this, get_clock(), rclcpp::Duration(period_),
        [this]() { step(std::chrono::steady_clock::now()); });
    return;
  }

  configure_process();
  running_ = true;
  loop_thread_ = std::thread([this]() { realtime_loop(); });
}

ControlFilterNode::~ControlFilterNode() {
  running_ = false;
  if (loop_thread_.joinable()) {
    loop_thread_.join();
  }
  if (cpu_dma_latency_fd_ >= 0) {
    close(cpu_dma_latency_fd_);
  }
}

void ControlFilterNode::configure_process() {
  if (!params_.realtime.enable) {
    RCLCPP_INFO(get_logger(), "realtime.enable is false: default scheduling.");
    return;
  }

  utsname uts;
  const std::string version = uname(&uts) == 0 ? uts.version : "";
  if (realtime_tools::has_realtime_kernel()) {
    RCLCPP_INFO(get_logger(), "PREEMPT_RT kernel detected.");
  } else {
    RCLCPP_WARN(get_logger(),
                "No PREEMPT_RT kernel (%s): best effort real time only, the "
                "loop latency is not bounded.%s",
                version.c_str(),
                version.find("PREEMPT_DYNAMIC") != std::string::npos
                    ? " The kernel is PREEMPT_DYNAMIC: booting it with "
                      "preempt=full lowers the latency."
                    : "");
  }

  if (params_.realtime.lock_memory) {
    rlimit limit;
    const bool unlimited = getrlimit(RLIMIT_MEMLOCK, &limit) == 0 &&
                           limit.rlim_cur == RLIM_INFINITY;
    if (!unlimited && geteuid() != 0) {
      RCLCPP_WARN(get_logger(),
                  "Memory not locked: the memlock limit (ulimit -l) is %lu kB, "
                  "and mlockall(MCL_FUTURE) would make later allocations "
                  "fail. Set it to unlimited (memlock in "
                  "/etc/security/limits.conf) to lock the memory.",
                  static_cast<unsigned long>(limit.rlim_cur / 1024));
    } else if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
      RCLCPP_WARN(get_logger(), "mlockall failed: %s.", errno_str().c_str());
    } else {
      // Freed memory stays in the heap (no trimming, no mmap'ed chunks), so
      // that it is not faulted in again.
      mallopt(M_TRIM_THRESHOLD, -1);
      mallopt(M_MMAP_MAX, 0);
      RCLCPP_INFO(get_logger(), "Process memory locked.");
    }
  }

  if (params_.realtime.cpu_dma_latency) {
    cpu_dma_latency_fd_ = open("/dev/cpu_dma_latency", O_WRONLY);
    const std::int32_t latency_us = 0;
    if (cpu_dma_latency_fd_ < 0) {
      RCLCPP_WARN(get_logger(),
                  "CPU DMA latency not set (/dev/cpu_dma_latency: %s): deep "
                  "C-states add wake-up latency.",
                  errno_str().c_str());
    } else if (write(cpu_dma_latency_fd_, &latency_us, sizeof(latency_us)) !=
               sizeof(latency_us)) {
      RCLCPP_WARN(get_logger(), "Writing /dev/cpu_dma_latency failed: %s.",
                  errno_str().c_str());
      close(cpu_dma_latency_fd_);
      cpu_dma_latency_fd_ = -1;
    } else {
      RCLCPP_INFO(get_logger(), "CPU DMA latency held at 0 us.");
    }
  }
}

void ControlFilterNode::configure_loop_thread() {
  // Wake-up precision of the non real time scheduling classes (50 us by
  // default). SCHED_FIFO threads have no slack.
  prctl(PR_SET_TIMERSLACK, 1UL, 0UL, 0UL, 0UL);
  if (!params_.realtime.enable) {
    return;
  }

  std::string affinity = "any CPU";
  if (params_.realtime.cpu >= 0) {
    const auto [ok, message] =
        realtime_tools::set_current_thread_affinity(params_.realtime.cpu);
    if (ok) {
      affinity = "CPU " + std::to_string(params_.realtime.cpu);
    } else {
      RCLCPP_WARN(get_logger(), "Setting the loop thread affinity failed: %s",
                  message.c_str());
    }
  }

  const auto priority = static_cast<int>(params_.realtime.priority);
  if (realtime_tools::configure_sched_fifo(priority)) {
    RCLCPP_INFO(get_logger(), "Filter loop thread: SCHED_FIFO %d on %s.",
                priority, affinity.c_str());
  } else {
    const std::string fifo_error = errno_str();
    const pid_t tid = static_cast<pid_t>(syscall(SYS_gettid));
    if (setpriority(PRIO_PROCESS, static_cast<id_t>(tid), -20) == 0) {
      RCLCPP_WARN(get_logger(),
                  "SCHED_FIFO %d not permitted (%s): filter loop thread at "
                  "nice -20 on %s. Allow it with rtprio in "
                  "/etc/security/limits.conf.",
                  priority, fifo_error.c_str(), affinity.c_str());
    } else {
      RCLCPP_WARN(get_logger(),
                  "SCHED_FIFO %d (%s) and nice -20 (%s) not permitted: filter "
                  "loop thread with the default scheduling on %s. Allow them "
                  "with rtprio and nice in /etc/security/limits.conf.",
                  priority, fifo_error.c_str(), errno_str().c_str(),
                  affinity.c_str());
    }
  }
}

void ControlFilterNode::realtime_loop() {
  configure_loop_thread();
  prefault_stack();

  const std::int64_t period = period_.count();
  std::int64_t next = monotonic_ns();
  while (running_.load(std::memory_order_relaxed)) {
    next += period;
    const timespec deadline = from_ns(next);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline,
                           nullptr) == EINTR) {
    }
    const std::int64_t wake = monotonic_ns();
    if (!running_.load(std::memory_order_relaxed)) {
      break;
    }

    step(std::chrono::steady_clock::now());

    const std::int64_t end = monotonic_ns();
    const std::int64_t latency = wake - next;
    cycles_.fetch_add(1, std::memory_order_relaxed);
    latency_sum_ns_.fetch_add(latency, std::memory_order_relaxed);
    atomic_max(latency_max_ns_, latency);
    atomic_max(exec_max_ns_, end - wake);
    if (end - next >= period) {
      // Missed the next deadline: skip the missed cycles rather than running
      // them in a burst.
      overruns_.fetch_add(1, std::memory_order_relaxed);
      next = end;
    }
  }
}

void ControlFilterNode::control_cb(const Control::SharedPtr msg) {
  // libfranka throws on a non finite command. Here the sample is dropped and
  // the last command is kept.
  std::vector<double> wrenches;
  pack_wrenches(msg->initial_state.contacts, wrenches);
  if (!all_finite(msg->feedforward.data) ||
      !all_finite(msg->feedback_gain.data) ||
      !all_finite(msg->initial_state.joint_state.position) ||
      !all_finite(msg->initial_state.joint_state.velocity) ||
      !all_finite(wrenches)) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                          "Non finite raw control dropped.");
    return;
  }
  RawCommand command;
  command.msg = *msg;
  command.received = std::chrono::steady_clock::now();
  command.valid = true;
  // Copies in this (non real time) thread. The loop swaps the buffers with a
  // try_lock and never waits.
  raw_buffer_.writeFromNonRT(command);
}

void ControlFilterNode::step(const std::chrono::steady_clock::time_point now) {
  const RawCommand* raw = raw_buffer_.readFromRT();
  if (raw == nullptr || !raw->valid) {
    return;
  }
  has_input_.store(true, std::memory_order_relaxed);
  if (std::chrono::duration<double>(now - raw->received).count() >
      params_.input_timeout) {
    input_stale_.store(true, std::memory_order_relaxed);
    return;
  }
  input_stale_.store(false, std::memory_order_relaxed);

  // Zero order hold of the last raw command. Headers, stamps (the LFC keys
  // the reference interpolation on initial_state.header.stamp), layouts and
  // next_states are kept as received. The copy reuses the capacity of out_.
  out_ = raw->msg;

  if (!bypass_) {
    if (params_.filter.feedforward) {
      feedforward_lp_.filter(gain_, out_.feedforward.data);
    }
    if (params_.filter.feedback_gain) {
      feedback_gain_lp_.filter(gain_, out_.feedback_gain.data);
    }
    auto& js = out_.initial_state.joint_state;
    if (params_.filter.initial_state) {
      if (js.name != joint_names_) {
        joint_names_ = js.name;
        position_lp_.reset();
        velocity_lp_.reset();
      }
      position_lp_.filter(gain_, js.position);
      velocity_lp_.filter(gain_, js.velocity);
    }
    auto& contacts = out_.initial_state.contacts;
    if (params_.filter.contact_wrench && !contacts.empty()) {
      if (!same_contact_names(contacts, contact_names_)) {
        contact_names_.clear();
        for (const auto& c : contacts) {
          contact_names_.push_back(c.name);
        }
        wrench_lp_.reset();
      }
      pack_wrenches(contacts, wrench_buf_);
      wrench_lp_.filter(gain_, wrench_buf_);
      unpack_wrenches(wrench_buf_, contacts);
    }
  }

  if (!rclcpp::ok()) {
    return;
  }
  try {
    control_pub_->publish(out_);
  } catch (const std::exception&) {
    // Context shut down while publishing (Ctrl-C).
    publish_errors_.fetch_add(1, std::memory_order_relaxed);
  }
}

void ControlFilterNode::report_stats() {
  if (!has_input_.load(std::memory_order_relaxed)) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Waiting for raw MPC commands on '%s'.",
                         control_sub_->get_topic_name());
  } else if (input_stale_.load(std::memory_order_relaxed)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "No raw MPC command for more than %.3f s, not "
                         "publishing.",
                         params_.input_timeout);
  }
  if (!loop_thread_.joinable()) {
    return;  // use_sim_time: no loop thread statistics.
  }

  const auto cycles = cycles_.exchange(0);
  const auto overruns = overruns_.exchange(0);
  const auto latency_sum = latency_sum_ns_.exchange(0);
  const auto latency_max = latency_max_ns_.exchange(0);
  const auto exec_max = exec_max_ns_.exchange(0);
  if (cycles == 0) {
    return;
  }
  const double latency_mean_us = 1e-3 * latency_sum / cycles;
  if (overruns > 0) {
    RCLCPP_WARN(get_logger(),
                "Filter loop: %lu overruns in %lu cycles (wake-up latency mean "
                "%.1f us, max %.1f us, execution max %.1f us, period %.1f us).",
                static_cast<unsigned long>(overruns),
                static_cast<unsigned long>(cycles), latency_mean_us,
                1e-3 * latency_max, 1e-3 * exec_max, 1e-3 * period_.count());
  } else if (params_.realtime.stats_period > 0.0) {
    RCLCPP_INFO(get_logger(),
                "Filter loop: %lu cycles, wake-up latency mean %.1f us, max "
                "%.1f us, execution max %.1f us.",
                static_cast<unsigned long>(cycles), latency_mean_us,
                1e-3 * latency_max, 1e-3 * exec_max);
  }
}

}  // namespace agimus_demo_07_tiago_pro_deburring_ported
