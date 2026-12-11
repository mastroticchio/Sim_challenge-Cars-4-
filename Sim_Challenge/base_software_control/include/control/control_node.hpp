#pragma once

#include <rclcpp/rclcpp.hpp>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "control/datatypes.hpp"
#include "control/racing_controller.hpp"
#include "custom_msgs/msg/sim_in.hpp"
#include "custom_msgs/msg/sim_out.hpp"

namespace control {

class ControlNode : public rclcpp::Node {
 private:
  using SteadyClock = std::chrono::steady_clock;

  rclcpp::Subscription<custom_msgs::msg::SimOut>::SharedPtr sub_sim_out_{nullptr};
  rclcpp::Publisher<custom_msgs::msg::SimIn>::SharedPtr pub_command_{nullptr};
  rclcpp::TimerBase::SharedPtr timer_{nullptr};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_params_handle_{nullptr};
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_set_params_handle_{nullptr};

  rclcpp::CallbackGroup::SharedPtr sub_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::CallbackGroup::SharedPtr timer_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  void SimOutCbk(const custom_msgs::msg::SimOut::SharedPtr msg);
  custom_msgs::msg::SimOut::SharedPtr sim_out_msg_{nullptr};
  SteadyClock::time_point sim_out_rx_time_{};
  std::uint64_t sim_out_seq_{0};
  std::mutex sim_out_msg_mutex_;

  rclcpp::Clock::SharedPtr clock_ = get_clock();

  RacingController controller_;
  double control_rate_hz_{100.0};
  double sim_out_timeout_s_{0.10};
  bool debug_log_{false};
  int log_counter_{0};

  std::atomic<bool> params_dirty_{false};
  bool params_initialized_{false};

  // Staleness & duplicate sample tracking
  double last_stamp_seen_{-1.0};
  SteadyClock::time_point last_stamp_change_{};
  double last_stamp_processed_{-1.0};
  std::uint64_t last_seq_processed_{0};
  bool have_last_cmd_{false};
  custom_msgs::msg::SimIn last_out_{};
  bool in_failsafe_{false};
  int last_fault_count_{0};

  void TimerLoop();
  void ReadParameters();
  void ApplyParameterChanges();
  rcl_interfaces::msg::SetParametersResult ValidateParameters(const std::vector<rclcpp::Parameter> &params);
  void Publish(const Command &cmd);
  double EstimateProfileLapTime() const;

 public:
  explicit ControlNode(const rclcpp::NodeOptions &node_options);
  ~ControlNode() override;
};

}  // namespace control
