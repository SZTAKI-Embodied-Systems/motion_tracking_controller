#pragma once

#include <atomic>
#include <chrono>

#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <legged_rl_controllers/RlController.h>

#include "motion_tracking_controller/MotionCommand.h"
#include "motion_tracking_controller/SafetyGuard.h"
#include "motion_tracking_controller/common.h"

namespace legged {
class MotionTrackingController : public RlController {
 public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

 protected:
  bool parserCommand(const std::string& name) override;
  bool parserObservation(const std::string& name) override;

  MotionCommandCfg cfg_;
  MotionCommandTerm::SharedPtr commandTerm_;

  // Controller to switch to when the reference motion ends (empty: keep running the policy).
  std::string onFinishController_;
  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr switchClient_;
  bool switchRequested_ = false;

  // Safety guard (docs/safety_guard.md).
  struct FootForce {
    std::atomic<double> force{0.};
    std::atomic<int64_t> receivedNs{0};  // steady clock; 0 = never received
  };
  void requestSwitch(const std::vector<std::string>& activate);
  SafetyInputs safetyInputs();
  void writeHold();
  void writeDamping();
  void startPolicy();

  SafetyGuard guard_;
  std::string fallbackController_;
  FootForce footForces_[2];
  std::vector<rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr> wrenchSubscribers_;
  vector_t holdPosition_, holdStiffness_, holdDamping_;
  bool holdCaptured_ = false;
  SafetyGuard::Phase lastPhase_ = SafetyGuard::Phase::Waiting;
};

}  // namespace legged
