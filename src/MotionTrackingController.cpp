#include "motion_tracking_controller/MotionTrackingController.h"

#include <algorithm>
#include <cmath>
#include <optional>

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

    const SafetyGuardCfg d;
    auto_declare("safety.enabled", d.enabled);
    auto_declare("safety.fallback_controller", std::string("standby_controller"));
    auto_declare("safety.foot_wrench_topics", std::vector<std::string>{"/wrench_LL_FOOT", "/wrench_LR_FOOT"});
    auto_declare("safety.start.min_height", d.minHeight);
    auto_declare("safety.start.max_height", d.maxHeight);
    auto_declare("safety.start.max_speed", d.maxStartSpeed);
    auto_declare("safety.start.max_tilt", d.maxTilt);
    auto_declare("safety.start.max_step", d.maxStartStep);
    auto_declare("safety.start.min_foot_force", d.minFootForce);
    auto_declare("safety.start.max_force_age", d.maxForceAge);
    auto_declare("safety.start.confirm_time", d.confirmTime);
    auto_declare("safety.start.timeout", d.startTimeout);
    auto_declare("safety.run.max_position_step", d.maxPositionStep);
    auto_declare("safety.run.max_speed", d.maxRunSpeed);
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

  switchClient_ = get_node()->create_client<controller_manager_msgs::srv::SwitchController>("/controller_manager/switch_controller");
  onFinishController_ = get_node()->get_parameter("motion.on_finish_controller").as_string();
  if (!onFinishController_.empty()) {
    RCLCPP_INFO_STREAM(get_node()->get_logger(), "Will switch to '" << onFinishController_ << "' after motion frame "
                                                                      << policy->getLastFrame());
  }

  // Safety guard parameters and foot force subscriptions.
  auto p = [this](const std::string& name) { return get_node()->get_parameter(name); };
  SafetyGuardCfg c;
  c.enabled = p("safety.enabled").as_bool();
  c.minHeight = p("safety.start.min_height").as_double();
  c.maxHeight = p("safety.start.max_height").as_double();
  c.maxStartSpeed = p("safety.start.max_speed").as_double();
  c.maxStartStep = p("safety.start.max_step").as_double();
  c.maxTilt = p("safety.start.max_tilt").as_double();
  c.minFootForce = p("safety.start.min_foot_force").as_double();
  c.maxForceAge = p("safety.start.max_force_age").as_double();
  c.confirmTime = p("safety.start.confirm_time").as_double();
  c.startTimeout = p("safety.start.timeout").as_double();
  c.maxPositionStep = p("safety.run.max_position_step").as_double();
  c.maxRunSpeed = p("safety.run.max_speed").as_double();
  guard_.setConfig(c);
  fallbackController_ = p("safety.fallback_controller").as_string();

  const auto topics = p("safety.foot_wrench_topics").as_string_array();
  if (topics.size() != 2) {
    RCLCPP_ERROR(get_node()->get_logger(), "safety.foot_wrench_topics needs exactly two topics (left, right)");
    return CallbackReturn::ERROR;
  }
  wrenchSubscribers_.clear();
  for (size_t i = 0; i < 2; ++i) {
    wrenchSubscribers_.push_back(get_node()->create_subscription<geometry_msgs::msg::WrenchStamped>(
        topics[i], rclcpp::SensorDataQoS(), [this, i](const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
          footForces_[i].force = msg->wrench.force.z;
          footForces_[i].receivedNs = std::chrono::steady_clock::now().time_since_epoch().count();
        }));
  }
  RCLCPP_INFO_STREAM(get_node()->get_logger(),
                     "Safety guard " << (c.enabled ? "ON" : "OFF") << ": start needs height [" << c.minHeight << ", " << c.maxHeight
                                     << "] m, speed < " << c.maxStartSpeed << " m/s, tilt < " << c.maxTilt << " rad, steps < " << c.maxStartStep << " m, each foot > "
                                     << c.minFootForce << " N for " << c.confirmTime << " s (timeout " << c.startTimeout
                                     << " s, then '" << fallbackController_ << "'); while running, position step < "
                                     << c.maxPositionStep << " m and speed < " << c.maxRunSpeed << " m/s, else damping.");

  return RlController::on_configure(previous_state);
}

controller_interface::CallbackReturn MotionTrackingController::on_activate(const rclcpp_lifecycle::State& previous_state) {
  if (RlController::on_activate(previous_state) != controller_interface::CallbackReturn::SUCCESS) {
    return controller_interface::CallbackReturn::ERROR;
  }
  switchRequested_ = false;
  guard_.reset();
  holdCaptured_ = false;
  lastPhase_ = guard_.phase();
  if (guard_.phase() == SafetyGuard::Phase::Waiting) {
    RCLCPP_INFO(get_node()->get_logger(), "Safety guard: holding the current pose until the start check passes");
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type MotionTrackingController::update(const rclcpp::Time& time, const rclcpp::Duration& period) {
  const SafetyGuard::Phase before = guard_.phase();
  const SafetyGuard::Phase phase = guard_.update(safetyInputs(), period.seconds());
  if (phase != lastPhase_) {
    lastPhase_ = phase;
    if (phase == SafetyGuard::Phase::Running) {
      RCLCPP_INFO_STREAM(get_node()->get_logger(), "Safety guard: " << guard_.reason() << ", starting the motion");
    } else if (phase == SafetyGuard::Phase::Refused) {
      RCLCPP_ERROR_STREAM(get_node()->get_logger(), "Safety guard: " << guard_.reason() << ". Switching to '" << fallbackController_ << "'");
      requestSwitch(fallbackController_.empty() ? std::vector<std::string>{} : std::vector<std::string>{fallbackController_});
    } else if (phase == SafetyGuard::Phase::Tripped) {
      RCLCPP_ERROR_STREAM(get_node()->get_logger(), "Safety guard TRIPPED: " << guard_.reason()
                                                                              << ". Policy stopped, damping only. Restart the launch before the next try.");
      requestSwitch({});
    }
  }

  switch (phase) {
    case SafetyGuard::Phase::Waiting:
    case SafetyGuard::Phase::Refused:
      writeHold();
      return controller_interface::return_type::OK;
    case SafetyGuard::Phase::Tripped:
      writeDamping();
      return controller_interface::return_type::OK;
    case SafetyGuard::Phase::Running:
      if (before == SafetyGuard::Phase::Waiting) {
        startPolicy();  // anchor the motion now that the estimate is trusted
      }
      break;
  }

  const auto ret = step(time, period);

  if (!onFinishController_.empty() && !switchRequested_ && std::dynamic_pointer_cast<MotionOnnxPolicy>(policy_)->isMotionFinished()) {
    requestSwitch({onFinishController_});
    RCLCPP_INFO_STREAM(get_node()->get_logger(), "Motion finished, switching to '" << onFinishController_ << "'");
  }

  return ret;
}

void MotionTrackingController::requestSwitch(const std::vector<std::string>& activate) {
  if (switchRequested_) {
    return;
  }
  switchRequested_ = true;
  auto request = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
  request->activate_controllers = activate;
  request->deactivate_controllers = {get_node()->get_name()};
  request->strictness = controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
  request->activate_asap = true;
  // Asynchronous: the controller manager performs the switch outside this real-time update.
  switchClient_->async_send_request(request);
}

SafetyInputs MotionTrackingController::safetyInputs() {
  const auto& model = leggedModel();
  SafetyInputs in;
  const vector_t& q = model->getGeneralizedPosition();
  in.position = q.head<3>();
  in.linearVelocity = model->getGeneralizedVelocity().head<3>();
  const double up = model->getBaseRotation().toRotationMatrix()(2, 2);
  in.tilt = std::acos(std::clamp(up, -1.0, 1.0));
  const int64_t now = std::chrono::steady_clock::now().time_since_epoch().count();
  const double maxAgeNs = guard_.config().maxForceAge * 1e9;
  auto force = [&](const FootForce& f) -> std::optional<double> {
    const int64_t received = f.receivedNs.load();
    if (received == 0 || static_cast<double>(now - received) > maxAgeNs) {
      return std::nullopt;
    }
    return f.force.load();
  };
  in.leftForce = force(footForces_[0]);
  in.rightForce = force(footForces_[1]);
  return in;
}

void MotionTrackingController::writeHold() {
  // Hold the joint positions of the first update with the policy's own gains (no balancing, like standby).
  if (!holdCaptured_) {
    const auto& model = leggedModel();
    const vector_t& q = model->getGeneralizedPosition();
    const auto& policyJoints = policy_->getJointNames();
    const size_t n = jointNameInControl_.size();
    holdPosition_ = vector_t::Zero(n);
    holdStiffness_ = vector_t::Zero(n);
    holdDamping_ = vector_t::Zero(n);
    for (size_t i = 0; i < n; ++i) {
      holdPosition_[i] = q[7 + model->getJointIndex(jointNameInControl_[i])];
      const auto it = std::find(policyJoints.begin(), policyJoints.end(), jointNameInControl_[i]);
      if (it != policyJoints.end()) {
        const auto k = static_cast<Eigen::Index>(it - policyJoints.begin());
        holdStiffness_[i] = policy_->getJointStiffness()[k];
        holdDamping_[i] = policy_->getJointDamping()[k];
      }
    }
    holdCaptured_ = true;
  }
  setPositions(holdPosition_);
  setVelocities(vector_t::Zero(holdPosition_.size()));
  setEfforts(vector_t::Zero(holdPosition_.size()));
  setStiffnesses(holdStiffness_);
  setDampings(holdDamping_);
}

void MotionTrackingController::writeDamping() {
  if (!holdCaptured_) {
    writeHold();  // fills the gain vectors
  }
  const auto n = holdPosition_.size();
  setVelocities(vector_t::Zero(n));
  setEfforts(vector_t::Zero(n));
  setStiffnesses(vector_t::Zero(n));
  setDampings(holdDamping_);
}

void MotionTrackingController::startPolicy() {
  // Same resets as RlController::on_activate, repeated now that the estimate passed the start check:
  // MotionCommandTerm::reset() anchors the reference motion to the current estimated torso pose.
  policy_->reset();
  commandManager_->reset();
  observationManager_->reset();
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
