//
// Created by qiayuanl on 5/14/25.
//

#pragma once

#include <legged_rl_controllers/OnnxPolicy.h>

#include <limits>

namespace legged {

class MotionOnnxPolicy : public OnnxPolicy {
 public:
  using SharedPtr = std::shared_ptr<MotionOnnxPolicy>;
  MotionOnnxPolicy(const std::string& modelPath, size_t startStep) : OnnxPolicy(modelPath), startStep_(startStep) {}

  void init() override;
  void reset() override;
  vector_t forward(const vector_t& observations) override;

  std::string getAnchorBodyName() const { return anchorBodyName_; }
  std::vector<std::string> getBodyNames() const { return bodyNames_; }

  const vector_t& getJointPosition() const { return jointPosition_; }
  const vector_t& getJointVelocity() const { return jointVelocity_; }
  const std::vector<vector3_t>& getBodyPositions() const { return bodyPositions_; }
  const std::vector<quaternion_t>& getBodyOrientations() const { return bodyOrientations_; }

  // Index of the last frame of the reference motion (found by probing the model's clipped time_step).
  size_t getLastFrame() const { return lastFrame_; }
  // True once the frame of the most recent forward() call is the last frame of the motion.
  bool isMotionFinished() const { return timeStep_ > lastFrame_; }

  void parseMetadata() override;
  void checkInputOutput() override;

 protected:
  size_t findLastFrame();
  vector_t referenceAt(size_t step);

  size_t timeStep_ = 0, startStep_ = 0;
  size_t lastFrame_ = std::numeric_limits<size_t>::max();
  vector_t jointPosition_;
  vector_t jointVelocity_;
  std::vector<vector3_t> bodyPositions_;
  std::vector<quaternion_t> bodyOrientations_;
  std::string anchorBodyName_;
  std::vector<std::string> bodyNames_;
};

}  // namespace legged
