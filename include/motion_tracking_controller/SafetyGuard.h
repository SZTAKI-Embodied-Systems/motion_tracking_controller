//
// Start and run-time plausibility checks for the base state estimate.
// Header-only and free of ROS so it can be unit tested (test/test_safety_guard.cpp).
// See docs/safety_guard.md for the background.
//

#pragma once

#include <cmath>
#include <optional>
#include <sstream>
#include <string>

#include <Eigen/Core>

namespace legged {

struct SafetyGuardCfg {
  bool enabled = true;
  // Start check: every condition must hold for confirmTime before the policy starts.
  double minHeight = 0.65;      // m, estimated pelvis height
  double maxHeight = 0.90;      // m
  double maxStartSpeed = 0.30;  // m/s, estimated base speed
  double maxTilt = 0.35;        // rad, angle between the pelvis z axis and vertical
  double maxStartStep = 0.05;   // m per update, the estimate must be steady (not in the middle of a correction)
  double minFootForce = 100.;   // N, estimated vertical force on EACH foot (estimator correction starts near 81 N)
  double maxForceAge = 0.10;    // s, foot force messages older than this count as missing
  double confirmTime = 0.20;    // s
  double startTimeout = 1.00;   // s, give up and hand back to the fallback controller
  // Run check, evaluated on every policy update.
  // m, change of the estimated position between two updates. Foot touchdowns move the estimate up to about
  // 0.2 m in one update while walking (sim); the policy survives anchor errors up to about 1 m (closed-loop replay).
  double maxPositionStep = 0.50;
  double maxRunSpeed = 6.0;       // m/s, estimated base speed
};

struct SafetyInputs {
  Eigen::Vector3d position;      // estimated base position, world frame
  Eigen::Vector3d linearVelocity;  // estimated base linear velocity (any frame, only its norm is used)
  double tilt = 0.;              // rad
  std::optional<double> leftForce, rightForce;  // N, empty when missing or too old
};

class SafetyGuard {
 public:
  enum class Phase { Waiting, Running, Refused, Tripped };

  explicit SafetyGuard(SafetyGuardCfg cfg = {}) : cfg_(cfg) {}
  void setConfig(const SafetyGuardCfg& cfg) { cfg_ = cfg; }
  const SafetyGuardCfg& config() const { return cfg_; }

  // Call when the controller is activated.
  void reset() {
    phase_ = cfg_.enabled ? Phase::Waiting : Phase::Running;
    waited_ = okFor_ = 0.;
    lastPosition_.reset();
    reason_ = cfg_.enabled ? "waiting for a plausible state estimate" : "safety guard disabled";
  }

  // Call once per controller update. Returns the phase after this update.
  Phase update(const SafetyInputs& in, double dt) {
    switch (phase_) {
      case Phase::Waiting: {
        waited_ += dt;
        const std::string problem = startProblem(in);
        lastPosition_ = in.position;
        if (problem.empty()) {
          okFor_ += dt;
          if (okFor_ + 1e-9 >= cfg_.confirmTime) {
            phase_ = Phase::Running;
            lastPosition_ = in.position;
            reason_ = "start check passed";
          }
        } else {
          okFor_ = 0.;
          reason_ = problem;
        }
        if (phase_ == Phase::Waiting && waited_ + 1e-9 >= cfg_.startTimeout) {
          phase_ = Phase::Refused;
          reason_ = "start refused after " + fmt(waited_) + " s: " + reason_;
        }
        break;
      }
      case Phase::Running: {
        if (!cfg_.enabled) break;
        const std::string problem = runProblem(in);
        if (!problem.empty()) {
          phase_ = Phase::Tripped;
          reason_ = problem;
        }
        lastPosition_ = in.position;
        break;
      }
      case Phase::Refused:
      case Phase::Tripped:
        break;
    }
    return phase_;
  }

  Phase phase() const { return phase_; }
  const std::string& reason() const { return reason_; }

  std::string startProblem(const SafetyInputs& in) const {
    std::string p;
    const double z = in.position.z(), v = in.linearVelocity.norm();
    if (!in.position.allFinite() || !in.linearVelocity.allFinite()) add(p, "estimate is not finite");
    if (z < cfg_.minHeight || z > cfg_.maxHeight)
      add(p, "height " + fmt(z) + " m outside [" + fmt(cfg_.minHeight) + ", " + fmt(cfg_.maxHeight) + "]");
    if (v > cfg_.maxStartSpeed) add(p, "speed " + fmt(v) + " m/s > " + fmt(cfg_.maxStartSpeed));
    if (in.tilt > cfg_.maxTilt) add(p, "tilt " + fmt(in.tilt) + " rad > " + fmt(cfg_.maxTilt));
    if (lastPosition_ && in.position.allFinite()) {
      const double step = (in.position - *lastPosition_).norm();
      if (step > cfg_.maxStartStep) add(p, "estimate not steady (moved " + fmt(step) + " m in one update)");
    }
    footProblem(p, "left", in.leftForce);
    footProblem(p, "right", in.rightForce);
    return p;
  }

  std::string runProblem(const SafetyInputs& in) const {
    std::string p;
    if (!in.position.allFinite() || !in.linearVelocity.allFinite()) add(p, "estimate is not finite");
    if (lastPosition_) {
      const double step = (in.position - *lastPosition_).norm();
      if (!(step <= cfg_.maxPositionStep)) add(p, "position estimate jumped " + fmt(step) + " m in one update (limit " + fmt(cfg_.maxPositionStep) + ")");
    }
    const double v = in.linearVelocity.norm();
    if (!(v <= cfg_.maxRunSpeed)) add(p, "speed estimate " + fmt(v) + " m/s > " + fmt(cfg_.maxRunSpeed));
    return p;
  }

 private:
  void footProblem(std::string& p, const char* side, const std::optional<double>& f) const {
    if (!f) {
      add(p, std::string(side) + " foot force missing");
    } else if (*f < cfg_.minFootForce) {
      add(p, std::string(side) + " foot " + fmt(*f) + " N < " + fmt(cfg_.minFootForce) + " N (feet not loaded?)");
    }
  }
  static void add(std::string& p, const std::string& s) { p += (p.empty() ? "" : "; ") + s; }
  static std::string fmt(double x) {
    std::ostringstream o;
    o.setf(std::ios::fixed);
    o.precision(std::abs(x) < 10 ? 2 : 1);
    o << x;
    return o.str();
  }

  SafetyGuardCfg cfg_;
  Phase phase_ = Phase::Waiting;
  double waited_ = 0., okFor_ = 0.;
  std::optional<Eigen::Vector3d> lastPosition_;
  std::string reason_;
};

}  // namespace legged
