#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "farol2_inner_loop/controller_pid.hpp"
#include <farol2_utils/angles.hpp>

using farol_control::ControllerPID;

TEST(ControllerPID, LegacyConfigureOverloadsCompile) {
  ControllerPID pid;
  pid.configure(1, 0, 0, 0, 0, 0, -30, 30, true, false);
  EXPECT_DOUBLE_EQ(pid.callController(0, 1, 0, 0, .1), 1);
}

TEST(ControllerPID, PositionalIntegralWorksAboveHalfLimit) {
  ControllerPID pid;
  pid.configure(20, 1, 0, -30, 30, false, false);
  pid.callController(0, 1, 0, 0, .1);
  EXPECT_GT(pid.callController(0, 1, 0, 0, .1), 20.1);
}

TEST(ControllerPID, PositionalIntegralRecoversWithAsymmetricLimits) {
  ControllerPID pid;
  pid.configure(0, 10, 0, -2, 10, false, false);
  for (int i = 0; i < 100; ++i) pid.callController(0, 1, 0, 0, .1);
  EXPECT_LE(pid.getIntegralTerm(), 10);
  EXPECT_LT(pid.callController(0, -1, 0, 0, .1), 10);
  for (int i = 0; i < 100; ++i) pid.callController(0, -1, 0, 0, .1);
  EXPECT_GE(pid.getIntegralTerm(), -2);
  EXPECT_GT(pid.callController(0, 1, 0, 0, .1), -2);
}

TEST(ControllerPID, DifferentiatorHandlesWrappedStateCrossing) {
  ControllerPID pid;
  pid.configure(0, 0, 1, -10, 10, true, true);
  const double pi = farol2_utils::pi_v<double>;
  pid.callController(pi - .01, pi - .01, 0, 0, .1);
  EXPECT_LT(std::abs(pid.callController(-pi + .01, -pi + .01, 0, 0, .1)), .1);
}

TEST(ControllerPID, ResetAndGainChangeClearAccumulatedEffort) {
  for (bool delta : {false, true}) {
    ControllerPID pid;
    pid.configure(10, 1, 0, -30, 30, delta, false);
    for (int i = 0; i < 10; ++i) pid.callController(0, 1, 0, 0, .1);
    pid.reset();
    EXPECT_DOUBLE_EQ(pid.callController(0, 0, 0, 0, .1), 0);
    pid.callController(0, 1, 0, 0, .1);
    pid.setGains(0, 0, 0, 0, 0, 0);
    EXPECT_DOUBLE_EQ(pid.callController(0, 1, 0, 0, .1), 0);
  }
}

TEST(ControllerPID, FeedforwardUsesSignedQuadraticRateAndDebugMatchesCommand) {
  for (bool delta : {false, true}) {
    ControllerPID pid;
    pid.configure(0, 0, 0, 2, 3, 4, -100, 100, delta, false);
    EXPECT_DOUBLE_EQ(pid.callController(0, 0, 2, 0, 1, .1), 20);
    EXPECT_DOUBLE_EQ(pid.callController(0, 0, -2, 0, 1, .1), -12);
    EXPECT_DOUBLE_EQ(pid.getOutput(), -12);
    EXPECT_DOUBLE_EQ(pid.getFFTerm(), -12);
  }
}

TEST(ControllerPID, RejectsInvalidInputsWithoutPoisoningNextCycle) {
  ControllerPID pid;
  pid.configure(10, 0, 1, -30, 30, true, false);
  EXPECT_DOUBLE_EQ(pid.callController(std::numeric_limits<double>::quiet_NaN(), 1, 0, 0, .1), 0);
  EXPECT_DOUBLE_EQ(pid.callController(0, 1, 0, 0, 0), 0);
  EXPECT_DOUBLE_EQ(pid.callController(0, 1, 0, 0, .1), 10);
  EXPECT_THROW(pid.configure(1, 0, 0, 2, -2, false), std::invalid_argument);
}

TEST(ControllerPID, MblackSurgeReducedModelTracksForwardAndReverse) {
  // mblack sim.yaml: effective surge mass 28.5 + 20 kg,
  // drag 0.2*u + 25*|u|*u. This isolates feedback and PID from ROS/allocation.
  for (bool delta : {false, true}) {
    ControllerPID pid;
    pid.configure(10, 1, 0, -30, 30, delta, false);
    double speed = 0;
    for (double reference : {1.0, -0.5, 0.0}) {
      for (int i = 0; i < 4000; ++i) {
        const double force = pid.callController(speed, reference, 0, 0, .1);
        speed += .1 * (force - .2 * speed - 25 * std::abs(speed) * speed) / 48.5;
        ASSERT_TRUE(std::isfinite(speed));
        ASSERT_LE(std::abs(force), 30);
      }
      EXPECT_NEAR(speed, reference, .01);
    }
  }
}
