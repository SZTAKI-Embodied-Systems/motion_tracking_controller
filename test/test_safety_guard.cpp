// Unit tests for SafetyGuard, using numbers from the 2026-12-10 incident (docs/safety_guard.md).
#include <gtest/gtest.h>

#include "motion_tracking_controller/SafetyGuard.h"

using legged::SafetyGuard;
using legged::SafetyInputs;
using Phase = SafetyGuard::Phase;
constexpr double dt = 0.02;  // walking_controller runs at 50 Hz

SafetyInputs standing() {  // healthy: feet loaded, estimate plausible
  SafetyInputs in;
  in.position = {0.0, 0.0, 0.77};
  in.linearVelocity = {0.0, 0.0, 0.0};
  in.leftForce = 160.;
  in.rightForce = 165.;
  return in;
}

Phase runFor(SafetyGuard& g, const SafetyInputs& in, double seconds) {
  for (int i = 0; i < static_cast<int>(seconds / dt + 0.5); ++i) g.update(in, dt);
  return g.phase();
}

TEST(SafetyGuard, StartsAfterConfirmTimeWhenHealthy) {
  SafetyGuard g;
  g.reset();
  EXPECT_EQ(runFor(g, standing(), 0.18), Phase::Waiting);
  EXPECT_EQ(runFor(g, standing(), 0.02), Phase::Running);
}

TEST(SafetyGuard, RefusesTheIncidentState) {
  // 89.03 s in the incident: estimate 140 m high, 4.2 m/s, robot hanging with 31 N and 22 N on the feet.
  SafetyGuard g;
  g.reset();
  SafetyInputs in;
  in.position = {-70.6, -9.2, 140.2};
  in.linearVelocity = {-1.9, -0.7, 4.2};
  in.leftForce = 31.;
  in.rightForce = 22.;
  EXPECT_EQ(runFor(g, in, 0.98), Phase::Waiting);
  EXPECT_EQ(runFor(g, in, 0.02), Phase::Refused);
  EXPECT_NE(g.reason().find("height"), std::string::npos);
  EXPECT_NE(g.reason().find("left foot"), std::string::npos);
}

TEST(SafetyGuard, RefusesHangingInStandbyEvenWithAGoodEstimate) {
  // Standby on a taut gantry right after launch: estimate still fine, feet carry about 45 N each.
  SafetyGuard g;
  g.reset();
  SafetyInputs in = standing();
  in.leftForce = 43.;
  in.rightForce = 46.;
  EXPECT_EQ(runFor(g, in, 1.0), Phase::Refused);
  EXPECT_NE(g.reason().find("feet not loaded"), std::string::npos);
}

TEST(SafetyGuard, RefusesWhenFootForcesAreMissing) {
  SafetyGuard g;
  g.reset();
  SafetyInputs in = standing();
  in.rightForce.reset();
  EXPECT_EQ(runFor(g, in, 1.0), Phase::Refused);
  EXPECT_NE(g.reason().find("right foot force missing"), std::string::npos);
}

TEST(SafetyGuard, ToleratesAShortBadPeriodBeforeStart) {
  // After the switch the estimator restarts and briefly reports (0, 0, 0): must not refuse because of that.
  SafetyGuard g;
  g.reset();
  SafetyInputs zero = standing();
  zero.position = {0, 0, 0};
  runFor(g, zero, 0.1);
  // The snap from (0, 0, 0) to 0.77 m is itself "not steady", so the confirm time starts one update later.
  EXPECT_EQ(runFor(g, standing(), 0.2), Phase::Waiting);
  EXPECT_EQ(runFor(g, standing(), 0.02), Phase::Running);
}

TEST(SafetyGuard, ConfirmTimeRestartsAfterAGlitch) {
  SafetyGuard g;
  g.reset();
  runFor(g, standing(), 0.1);
  SafetyInputs low = standing();
  low.leftForce = 50.;
  g.update(low, dt);
  EXPECT_EQ(runFor(g, standing(), 0.18), Phase::Waiting);
  EXPECT_EQ(runFor(g, standing(), 0.02), Phase::Running);
}

TEST(SafetyGuard, TripsOnTheIncidentJump) {
  SafetyGuard g;
  g.reset();
  runFor(g, standing(), 0.2);
  ASSERT_EQ(g.phase(), Phase::Running);
  SafetyInputs in = standing();
  in.position = {-70.8, -9.2, 140.7};  // would already be refused at start; here: jump while running
  g.update(in, dt);
  EXPECT_EQ(g.phase(), Phase::Tripped);
  EXPECT_NE(g.reason().find("jumped"), std::string::npos);
}

TEST(SafetyGuard, TripsOnASmallSnapAfterHanging) {
  // After 9 s of hanging the height had drifted about 0.6 m; a foot touch snaps it back.
  SafetyGuard g;
  g.reset();
  runFor(g, standing(), 0.2);
  SafetyInputs in = standing();
  in.position.z() = 0.77 - 0.6;
  g.update(in, dt);
  EXPECT_EQ(g.phase(), Phase::Tripped);
}

TEST(SafetyGuard, RefusesWhileTheEstimateIsStillMoving) {
  // A correction in progress: 6 cm per update while everything else looks fine.
  SafetyGuard g;
  g.reset();
  SafetyInputs in = standing();
  for (int i = 0; i < 50; ++i) {
    in.position.x() += 0.06;
    g.update(in, dt);
  }
  EXPECT_EQ(g.phase(), Phase::Refused);
  EXPECT_NE(g.reason().find("not steady"), std::string::npos);
}

TEST(SafetyGuard, DoesNotTripOnAFootTouchdownCorrection) {
  // Seen in sim while walking: a touchdown moves the estimate 0.11-0.19 m within one update.
  SafetyGuard g;
  g.reset();
  runFor(g, standing(), 0.2);
  SafetyInputs in = standing();
  in.position.x() += 0.19;
  g.update(in, dt);
  EXPECT_EQ(g.phase(), Phase::Running) << g.reason();
}

TEST(SafetyGuard, DoesNotTripWhileWalkingFast) {
  SafetyGuard g;
  g.reset();
  runFor(g, standing(), 0.2);
  SafetyInputs in = standing();
  in.leftForce.reset();  // feet lift while walking: not a run-time condition
  in.rightForce = 0.;
  in.linearVelocity = {2.5, 0.3, 0.2};
  for (int i = 0; i < 500; ++i) {  // 10 s at 2.5 m/s with a 2 cm height oscillation
    in.position += in.linearVelocity * dt;
    in.position.z() = 0.77 + 0.02 * std::sin(i * 0.5);
    g.update(in, dt);
  }
  EXPECT_EQ(g.phase(), Phase::Running) << g.reason();
}

TEST(SafetyGuard, TripsOnNonFiniteEstimate) {
  SafetyGuard g;
  g.reset();
  runFor(g, standing(), 0.2);
  SafetyInputs in = standing();
  in.linearVelocity.x() = std::nan("");
  g.update(in, dt);
  EXPECT_EQ(g.phase(), Phase::Tripped);
}

TEST(SafetyGuard, DisabledRunsImmediately) {
  legged::SafetyGuardCfg c;
  c.enabled = false;
  SafetyGuard g(c);
  g.reset();
  SafetyInputs in = standing();
  in.position.z() = 140.;
  EXPECT_EQ(g.update(in, dt), Phase::Running);
  in.position.z() = 0.7;
  EXPECT_EQ(g.update(in, dt), Phase::Running);
}
