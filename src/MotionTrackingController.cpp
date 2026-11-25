#include "motion_tracking_controller/MotionTrackingController.h"

#include "motion_tracking_controller/MotionCommand.h"
#include "motion_tracking_controller/MotionObservation.h"

namespace legged {
controller_interface::CallbackReturn MotionTrackingController::on_init() {
  if (RlController::on_init() != controller_interface::CallbackReturn::SUCCESS) {
    return controller_interface::CallbackReturn::ERROR;
  }

  try {
    auto_declare("motion.start_step", 0);
    auto_declare("motion.on_finish_controller", std::string("standby_controller"));
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception during init: %s", e.what());
    return CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn MotionTrackingController::on_configure(const rclcpp_lifecycle::State& previous_state) {
  const auto policyPath = get_node()->get_parameter("policy.path").as_string();
  const auto startStep = static_cast<size_t>(get_node()->get_parameter("motion.start_step").as_int());

  policy_ = std::make_shared<MotionOnnxPolicy>(policyPath, startStep);
  policy_->init();

  auto policy = std::dynamic_pointer_cast<MotionOnnxPolicy>(policy_);
  cfg_.anchorBody = policy->getAnchorBodyName();
  cfg_.bodyNames = policy->getBodyNames();
  RCLCPP_INFO_STREAM(rclcpp::get_logger("MotionTrackingController"), "Load Onnx model from " << policyPath << " successfully !");

  onFinishController_ = get_node()->get_parameter("motion.on_finish_controller").as_string();
  if (!onFinishController_.empty()) {
    switchClient_ =
        get_node()->create_client<controller_manager_msgs::srv::SwitchController>("/controller_manager/switch_controller");
    RCLCPP_INFO_STREAM(get_node()->get_logger(), "Will switch to '" << onFinishController_ << "' after motion frame "
                                                                      << policy->getLastFrame());
  }

  return RlController::on_configure(previous_state);
}

controller_interface::CallbackReturn MotionTrackingController::on_activate(const rclcpp_lifecycle::State& previous_state) {
  if (RlController::on_activate(previous_state) != controller_interface::CallbackReturn::SUCCESS) {
    return controller_interface::CallbackReturn::ERROR;
  }
  switchRequested_ = false;

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type MotionTrackingController::update(const rclcpp::Time& time, const rclcpp::Duration& period) {
  const auto ret = step(time, period);

  if (switchClient_ && !switchRequested_ && std::dynamic_pointer_cast<MotionOnnxPolicy>(policy_)->isMotionFinished()) {
    switchRequested_ = true;
    auto request = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
    request->activate_controllers = {onFinishController_};
    request->deactivate_controllers = {get_node()->get_name()};
    request->strictness = controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
    request->activate_asap = true;
    // Asynchronous: the controller manager performs the switch outside this real-time update.
    switchClient_->async_send_request(request);
    RCLCPP_INFO_STREAM(get_node()->get_logger(), "Motion finished, switching to '" << onFinishController_ << "'");
  }

  return ret;
}

controller_interface::CallbackReturn MotionTrackingController::on_deactivate(const rclcpp_lifecycle::State& previous_state) {
  if (RlController::on_deactivate(previous_state) != controller_interface::CallbackReturn::SUCCESS) {
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

bool MotionTrackingController::parserCommand(const std::string& name) {
  if (RlController::parserCommand(name)) {
    return true;
  }
  if (name == "motion") {
    commandTerm_ = std::make_shared<MotionCommandTerm>(cfg_, std::dynamic_pointer_cast<MotionOnnxPolicy>(policy_));
    commandManager_->addTerm(commandTerm_);
    return true;
  }
  return false;
}

bool MotionTrackingController::parserObservation(const std::string& name) {
  if (RlController::parserObservation(name)) {
    return true;
  }
  if (name == "motion_ref_pos_b" || name == "motion_anchor_pos_b") {
    observationManager_->addTerm(std::make_shared<MotionAnchorPosition>(commandTerm_));
  } else if (name == "motion_ref_ori_b" || name == "motion_anchor_ori_b") {
    observationManager_->addTerm(std::make_shared<MotionAnchorOrientation>(commandTerm_));
  } else if (name == "robot_body_pos") {
    observationManager_->addTerm(std::make_shared<RobotBodyPosition>(commandTerm_));
  } else if (name == "robot_body_ori") {
    observationManager_->addTerm(std::make_shared<RobotBodyOrientation>(commandTerm_));
  } else {
    return false;
  }
  return true;
}

}  // namespace legged

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(legged::MotionTrackingController, controller_interface::ControllerInterface)
