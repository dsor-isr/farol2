#include <gtest/gtest.h>
#include <algorithm>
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

TEST(ControllerPID, MissingRateUsesFilteredDerivativeForDampingAndFeedforward) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (bool delta : {false, true}) {
    ControllerPID pid;
    pid.configure(0, 0, 1, 2, 3, 0, -100, 100, delta, false, 1.0);
    EXPECT_DOUBLE_EQ(pid.callController(0, 0, nan, 0, 0, .1), 0);
    const double rate = (2.0 / 2.1) * .2;
    EXPECT_NEAR(pid.callController(.2, 0, nan, 0, 0, .1),
      -rate + 2 * rate + 3 * rate * std::abs(rate), 1e-12);
    EXPECT_NEAR(pid.state_rate_used_, rate, 1e-12);
    EXPECT_NEAR(pid.getFFTerm(), 2 * rate + 3 * rate * std::abs(rate), 1e-12);
  }
}

TEST(ControllerPID, MeasuredRateHasPriorityAndKeepsFallbackHistoryCurrent) {
  ControllerPID pid;
  pid.configure(0, 0, 1, -100, 100, false, false);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double alpha = 1.9 / 2.1;
  const double beta = 2.0 / 2.1;
  EXPECT_DOUBLE_EQ(pid.callController(0, 0, 7, 0, 0, .1), -7);
  EXPECT_DOUBLE_EQ(pid.callController(.1, 0, 4, 0, 0, .1), -4);
  double estimated_rate = beta * .1;
  estimated_rate = alpha * estimated_rate + beta * .1;
  EXPECT_NEAR(pid.callController(.2, 0, nan, 0, 0, .1), -estimated_rate, 1e-12);
  EXPECT_NEAR(pid.state_rate_used_, estimated_rate, 1e-12);
  estimated_rate = alpha * estimated_rate + beta * .1;
  EXPECT_DOUBLE_EQ(pid.callController(.3, 0, -3, 0, 0, .1), 3);
  estimated_rate = alpha * estimated_rate + beta * .1;
  EXPECT_NEAR(pid.callController(.4, 0, nan, 0, 0, .1), -estimated_rate, 1e-12);
  pid.reset();
  EXPECT_DOUBLE_EQ(pid.callController(10, 0, nan, 0, 0, .1), 0);
  EXPECT_DOUBLE_EQ(pid.state_rate_used_, 0);
}

TEST(ControllerPID, MissingRateDifferentiationWrapsAngleDifferences) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double pi = farol2_utils::pi_v<double>;
  for (bool delta : {false, true}) {
    ControllerPID pid;
    pid.configure(0, 0, 1, -100, 100, delta, true);
    EXPECT_DOUBLE_EQ(pid.callController(pi - .01, 0, nan, 0, 0, .1), 0);
    const double rate = (2.0 / 2.1) * .02;
    EXPECT_NEAR(pid.callController(-pi + .01, 0, nan, 0, 0, .1), -rate, 1e-12);
    EXPECT_NEAR(pid.state_rate_used_, rate, 1e-12);
  }
}

TEST(ControllerPID, InvalidInputsDoNotAdvanceFallbackHistory) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  ControllerPID pid;
  pid.configure(0, 0, 1, -100, 100, false, false);
  pid.callController(0, 0, 1, 0, 0, .1);
  EXPECT_DOUBLE_EQ(pid.callController(100, 0, inf, 0, 0, .1), 0);
  EXPECT_DOUBLE_EQ(pid.callController(100, 0, -inf, 0, 0, .1), 0);
  EXPECT_DOUBLE_EQ(pid.callController(nan, 0, nan, 0, 0, .1), 0);
  EXPECT_DOUBLE_EQ(pid.callController(100, nan, nan, 0, 0, .1), 0);
  EXPECT_DOUBLE_EQ(pid.callController(100, 0, nan, nan, 0, .1), 0);
  EXPECT_DOUBLE_EQ(pid.callController(100, 0, nan, 0, nan, .1), 0);
  EXPECT_DOUBLE_EQ(pid.callController(100, 0, nan, 0, 0, 0), 0);
  EXPECT_NEAR(pid.callController(.1, 0, nan, 0, 0, .1), -(2.0 / 2.1) * .1, 1e-12);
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

TEST(ControllerPID, HeldIntegralIgnoresErrorsAndResumesFromItsValue) {
  for (bool delta : {false, true}) {
    ControllerPID pid;
    pid.configure(10, 2, 1, -30, 30, delta, false);
    // Integral of a unit error over 2 s: 2 * 1 * 2 = 4.
    for (int i = 0; i < 20; ++i) pid.callController(0, 1, 0, 0, .1);
    EXPECT_NEAR(pid.callController(1, 1, 0, 0, 0, .1), 4, 1e-9);
    pid.holdIntegral(true);
    // Someone drives by hand: errors large enough to saturate both ways.
    for (double state : {6., -6., 3.}) {
      for (int i = 0; i < 50; ++i) pid.callController(state, 1, 0, 0, 0, .1);
      EXPECT_NEAR(pid.getOutput(), std::clamp(10 * (1 - state) + 4, -30., 30.), 1e-9);
    }
    EXPECT_NEAR(pid.callController(1, 1, 0, 0, 0, .1), 4, 1e-9);
    // P and D stay active.
    EXPECT_NEAR(pid.callController(.5, 1, 2, 0, 0, .1), 5 + 4 - 2, 1e-9);
    EXPECT_NEAR(pid.callController(1, 1, 0, 0, 0, .1), 4, 1e-9);
    pid.holdIntegral(false);
    EXPECT_NEAR(pid.callController(1, 1, 0, 0, 0, .1), 4, 1e-9);
    EXPECT_NEAR(pid.callController(0, 1, 0, 0, 0, .1), 10 + 4 + .2, 1e-9);
  }
}

TEST(ControllerPID, HoldAppliesFromTheFirstCycleAndSurvivesReset) {
  for (bool delta : {false, true}) {
    ControllerPID pid;
    pid.configure(1, 5, 0, -30, 30, delta, false);
    pid.holdIntegral(true);
    for (int cycle = 0; cycle < 2; ++cycle) {
      for (int i = 0; i < 100; ++i) pid.callController(0, 1, 0, 0, .1);
      EXPECT_NEAR(pid.getOutput(), 1, 1e-9);
      pid.reset();
    }
  }
}

TEST(ControllerPID, HoldingWhileSaturatedKeepsAPlausibleIntegral) {
  for (bool delta : {false, true}) {
    ControllerPID pid;
    pid.configure(100, 1, 0, -30, 30, delta, false);
    for (int i = 0; i < 20; ++i) pid.callController(0, 1, 0, 0, .1);
    ASSERT_DOUBLE_EQ(pid.getOutput(), 30);
    pid.holdIntegral(true);
    // With no error left, only the held integral remains: it must not be the
    // -70 that a saturated command seems to imply.
    EXPECT_NEAR(pid.callController(1, 1, 0, 0, 0, .1), 0, 1e-9);
  }
}
