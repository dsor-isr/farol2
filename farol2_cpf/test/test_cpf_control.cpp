#include "farol2_cpf/cpf_control.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

using farol2_cpf::EventTriggered;
using farol2_cpf::EventTriggeredConfig;
using farol2_cpf::EventTriggeredGains;
const std::vector<int64_t> complete{0, 1, 1, 1, 0, 1, 1, 1, 0};

TEST(Cpf, ValidatesTopologyAndIdentity)
{
  EXPECT_THROW(EventTriggered({}, 0, {}), std::invalid_argument);
  EXPECT_THROW(EventTriggered({0}, 0, {}), std::invalid_argument);
  EXPECT_THROW(EventTriggered({0, 1, 0}, 0, {}), std::invalid_argument);
  EXPECT_THROW(EventTriggered({0, 2, 1, 0}, 0, {}), std::invalid_argument);
  EXPECT_THROW(EventTriggered({1, 1, 1, 0}, 0, {}), std::invalid_argument);
  EXPECT_THROW(EventTriggered(complete, 3, {}), std::invalid_argument);
  EventTriggered controller(complete, 0, {});
  EXPECT_THROW(controller.changeTopology({0, 1, 1, 0}), std::invalid_argument);
  EXPECT_EQ(controller.networkSize(), 3U);
}

TEST(Cpf, ValidatesGainsAndTimeouts)
{
  EventTriggeredConfig config;
  config.c0 = -1.0;
  EXPECT_THROW(EventTriggered(complete, 0, config), std::invalid_argument);
  config = {};
  config.alpha = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(EventTriggered(complete, 0, config), std::invalid_argument);
  config = {};
  config.local_timeout = 0.0;
  EXPECT_THROW(EventTriggered(complete, 0, config), std::invalid_argument);
  config = {};
  config.max_broadcast_interval = config.peer_timeout;
  EXPECT_THROW(EventTriggered(complete, 0, config), std::invalid_argument);
}

TEST(Cpf, UsesPredictedNeighborMeanAndBoundedCorrection)
{
  EventTriggeredConfig config;
  config.k_epsilon = 0.4;
  EventTriggered controller(complete, 0, config);
  EXPECT_DOUBLE_EQ(controller.correction(1.0), 0.0);
  controller.update(1.0, 0, 3.0, 0.2);
  EXPECT_DOUBLE_EQ(controller.correction(1.0), 0.0);
  controller.update(0.0, 1, 0.0, 1.0);
  controller.update(0.0, 2, 1.0, 2.0);
  // At t=1 peers predict 1 and 3, so own gamma 3 is ahead of their mean 2.
  EXPECT_NEAR(controller.correction(1.0), -0.4 * std::tanh(1.0), 1e-12);
  controller.update(1.0, 0, -100.0, 0.2);
  EXPECT_NEAR(controller.correction(1.0), 0.4, 1e-12);
}

TEST(Cpf, LiveGainsPreserveSamplesTopologyAndBroadcastHistory)
{
  EventTriggered controller(complete, 0, {});
  controller.changeTopology({0, 1, 0, 0, 0, 1, 1, 0, 0});
  controller.update(0.0, 0, 1.0, 1.0);
  controller.update(0.0, 1, 0.0, 1.0);
  controller.update(0.0, 2, 100.0, 1.0);  // Not a neighbor in the selected topology.
  ASSERT_TRUE(controller.shouldBroadcast(0.0));
  controller.update(0.1, 0, 1.1, 1.0);
  controller.updateGains({0.4, 0.05, 0.0, 1.0});
  EXPECT_NEAR(controller.correction(0.1), -0.4 * std::tanh(1.0), 1e-12);
  EXPECT_DOUBLE_EQ(controller.gamma(), 1.1);
  EXPECT_DOUBLE_EQ(controller.speed(), 1.0);
  EXPECT_FALSE(controller.shouldBroadcast(0.1));  // Would be true if broadcast history reset.
  EXPECT_DOUBLE_EQ(controller.gains().k_epsilon, 0.4);
  controller.updateGains({0.0, 0.05, 0.0, 1.0});
  EXPECT_DOUBLE_EQ(controller.correction(0.1), 0.0);
  controller.updateGains({0.2, 0.05, 0.0, 1.0});
  EXPECT_NEAR(controller.correction(0.1), -0.2 * std::tanh(1.0), 1e-12);
}

TEST(Cpf, LiveThresholdGainsTakeEffectWithoutRestartingThresholdDecay)
{
  EventTriggeredConfig config;
  config.c0 = 0.0;
  config.c1 = 0.2;
  config.alpha = 0.0;
  EventTriggered controller(complete, 0, config);
  controller.update(0.0, 0, 0.0, 0.0);
  ASSERT_TRUE(controller.shouldBroadcast(0.0));
  controller.update(0.2, 0, 0.1, 0.0);
  EXPECT_FALSE(controller.shouldBroadcast(0.2));  // Error .1 is below threshold .2.
  auto gains = controller.gains();
  gains.alpha = 10.0;
  controller.updateGains(gains);
  EXPECT_TRUE(controller.shouldBroadcast(0.2));  // Uses original epoch: threshold .2*exp(-2).
  controller.update(0.3, 0, 0.2, 0.0);
  gains.c0 = 1.0;
  controller.updateGains(gains);
  EXPECT_FALSE(controller.shouldBroadcast(0.3));
  gains.c0 = 0.0;
  gains.c1 = 0.0;
  controller.updateGains(gains);
  EXPECT_TRUE(controller.shouldBroadcast(0.3));
}

TEST(Cpf, InvalidLiveGainsLeaveAllGainsAndControllerStateUnchanged)
{
  EventTriggered controller(complete, 0, {});
  controller.update(0.0, 0, 1.0, 0.0);
  controller.update(0.0, 1, 0.0, 0.0);
  ASSERT_TRUE(controller.shouldBroadcast(0.0));
  const auto original = controller.gains();
  const auto correction = controller.correction(0.0);
  for (auto field : {&EventTriggeredGains::k_epsilon, &EventTriggeredGains::c0,
      &EventTriggeredGains::c1, &EventTriggeredGains::alpha})
  {
    for (double invalid : {-1.0, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()})
    {
      auto gains = original;
      gains.k_epsilon = 0.9;  // A valid change in the same batch must not leak through.
      gains.*field = invalid;
      EXPECT_THROW(controller.updateGains(gains), std::invalid_argument);
      EXPECT_DOUBLE_EQ(controller.gains().k_epsilon, original.k_epsilon);
      EXPECT_DOUBLE_EQ(controller.gains().c0, original.c0);
      EXPECT_DOUBLE_EQ(controller.gains().c1, original.c1);
      EXPECT_DOUBLE_EQ(controller.gains().alpha, original.alpha);
      EXPECT_DOUBLE_EQ(controller.correction(0.0), correction);
      EXPECT_FALSE(controller.shouldBroadcast(0.0));
    }
  }
}

TEST(Cpf, DirectedTopologyChangesAndInactivePeers)
{
  EventTriggered controller(complete, 0, {});
  controller.update(0.0, 0, 1.0, 0.0);
  controller.update(0.0, 1, 0.0, 0.0);
  controller.update(0.0, 2, 2.0, 0.0);
  EXPECT_DOUBLE_EQ(controller.correction(0.0), 0.0);
  controller.changeTopology({0, 1, 0, 0, 0, 1, 1, 0, 0});
  EXPECT_LT(controller.correction(0.0), 0.0);
  controller.deactivate(1);
  EXPECT_DOUBLE_EQ(controller.correction(0.0), 0.0);
}

TEST(Cpf, ExpiresLocalAndPeerSamplesWithoutConfusingSilentEventsWithLostPeers)
{
  EventTriggered controller(complete, 0, {});
  controller.update(0.0, 1, 0.0, 0.0);
  controller.update(0.0, 0, 1.0, 0.0);
  EXPECT_LT(controller.correction(0.5), 0.0);
  EXPECT_DOUBLE_EQ(controller.correction(1.01), 0.0);  // Local stale.
  controller.update(2.0, 0, 1.0, 0.0);
  EXPECT_LT(controller.correction(2.0), 0.0);  // Peer still fresh.
  controller.update(3.1, 0, 1.0, 0.0);
  EXPECT_DOUBLE_EQ(controller.correction(3.1), 0.0);  // Peer expired.
}

TEST(Cpf, RejectsInvalidAndBackwardSamples)
{
  EventTriggered controller(complete, 0, {});
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(controller.update(0, 3, 0, 0));
  EXPECT_FALSE(controller.update(0, 0, nan, 0));
  EXPECT_FALSE(controller.update(0, 0, 0, nan));
  EXPECT_FALSE(controller.update(nan, 0, 0, 0));
  EXPECT_TRUE(controller.update(2, 0, 0, 0));
  EXPECT_FALSE(controller.update(1, 0, 0, 0));
  EXPECT_FALSE(controller.localFresh(1));
}

TEST(Cpf, FirstBroadcastThresholdDecaySpeedChangeAndHeartbeat)
{
  EventTriggeredConfig config;
  config.c0 = 0.01;
  config.c1 = 0.1;
  EventTriggered controller(complete, 0, config);
  EXPECT_FALSE(controller.shouldBroadcast(0.0));
  controller.update(0.0, 0, 0.0, 1.0);
  EXPECT_TRUE(controller.shouldBroadcast(0.0));
  controller.update(0.1, 0, 0.1, 1.0);
  EXPECT_FALSE(controller.shouldBroadcast(0.1));
  controller.update(0.2, 0, 0.31, 1.0);  // Error .11 exceeds decayed threshold.
  EXPECT_TRUE(controller.shouldBroadcast(0.2));
  controller.update(0.3, 0, 0.41, 2.0);  // Same gamma prediction, different advertised speed.
  EXPECT_TRUE(controller.shouldBroadcast(0.3));
  controller.update(1.31, 0, 2.43, 2.0);  // Exact prediction; heartbeat is still needed.
  EXPECT_TRUE(controller.shouldBroadcast(1.31));
  controller.reset();
  EXPECT_FALSE(controller.shouldBroadcast(1.4));
  controller.update(1.4, 0, 2.6, 2.0);
  EXPECT_TRUE(controller.shouldBroadcast(1.4));
}

TEST(Cpf, SynchronizesThreeProgressStatesWithEventTriggeredCommunication)
{
  EventTriggeredConfig config;
  config.k_epsilon = 0.2;
  config.c0 = 0.0001;
  config.c1 = 0.0;
  std::array<EventTriggered, 3> fleet{{
    {complete, 0, config}, {complete, 1, config}, {complete, 2, config}}};
  std::array<double, 3> gamma{0.0, 0.2, 0.4};
  constexpr double dt = 0.01, vd = 0.1;
  for (int step = 0; step < 3000; ++step) {
    const double time = step * dt;
    for (unsigned i = 0; i < fleet.size(); ++i) {fleet[i].update(time, i, gamma[i], vd);}
    for (unsigned i = 0; i < fleet.size(); ++i) {
      if (fleet[i].shouldBroadcast(time)) {
        for (unsigned j = 0; j < fleet.size(); ++j) {
          if (i != j) {fleet[j].update(time, i, gamma[i], vd);}
        }
      }
    }
    std::array<double, 3> rates;
    for (unsigned i = 0; i < fleet.size(); ++i) {rates[i] = vd + fleet[i].correction(time);}
    for (unsigned i = 0; i < fleet.size(); ++i) {gamma[i] += dt * rates[i];}
  }
  EXPECT_LT(*std::max_element(gamma.begin(), gamma.end()) -
    *std::min_element(gamma.begin(), gamma.end()), 0.001);
}
