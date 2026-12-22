#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <rudder_allocator.hpp>
#include <farol2_utils/angles.hpp>

using Method = RudderAllocator::Method;

namespace {
farol2_interfaces::msg::NavigationState navigation(double u, double v = 0.0, double r_deg = 0.0)
{
  farol2_interfaces::msg::NavigationState state;
  state.velocity_through_water.x = u;
  state.velocity_through_water.y = v;
  state.angular_velocity.z = r_deg;
  return state;
}

// Forward lift/drag law, independent of the allocation solver's inverse roots.
double yawTorque(double delta, double u, double v, double r, double distance,
  double lift_coefficient, double drag_constant, double drag_quadratic)
{
  const double lateral = v - r * distance;
  const double gamma = std::atan2(lateral, u);
  const double speed_squared = u * u + lateral * lateral;
  const double alpha = delta + gamma;
  const double lift = lift_coefficient * alpha * speed_squared;
  const double drag = (drag_constant + drag_quadratic * alpha * alpha) * speed_squared;
  return distance * (lift * std::cos(gamma) + drag * std::sin(gamma));
}
}  // namespace

TEST(RudderAllocator, FixedGainRetainsLegacyCommandsWithoutNavigation)
{
  RudderAllocator allocator(-0.6, 0.6, 4.0, 1.0, 0.0, 0.0, 0.0);
  auto state = navigation(std::numeric_limits<double>::quiet_NaN());
  state.angular_velocity.z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_NEAR(allocator.compute(state, 1.0).rudder_angle_rad, 1.0 / 7.0, 1e-12);
  EXPECT_DOUBLE_EQ(allocator.compute(state, 100.0).rudder_angle_rad, 0.6);
  EXPECT_DOUBLE_EQ(allocator.compute(state, -100.0).rudder_angle_rad, -0.6);
  EXPECT_DOUBLE_EQ(allocator.compute(state, 0.0).rudder_angle_rad, 0.0);
}

TEST(RudderAllocator, FlowModelEffectivenessScalesWithSpeedSquared)
{
  RudderAllocator allocator(-0.6, 0.6, 4.0, 1.0, 2.0, 0.0, 0.0);
  const auto slow = allocator.compute(navigation(1.0), 1.0, Method::FLOW_MODEL);
  const auto fast = allocator.compute(navigation(2.0), 1.0, Method::FLOW_MODEL);
  EXPECT_NEAR(slow.rudder_angle_rad, 0.125, 1e-12);
  EXPECT_NEAR(fast.rudder_angle_rad, slow.rudder_angle_rad / 4.0, 1e-12);
  EXPECT_DOUBLE_EQ(allocator.compute(navigation(1.0), 100.0,
    Method::FLOW_MODEL).rudder_angle_rad, 0.6);
  EXPECT_DOUBLE_EQ(allocator.compute(navigation(1.0), -100.0,
    Method::FLOW_MODEL).rudder_angle_rad, -0.6);
}

TEST(RudderAllocator, FlowModelInvertsLiftAndDragWithSwayAndYawMotion)
{
  RudderAllocator allocator(-0.6, 0.6, 2.0, 1.0, 2.0, 0.1, 0.8);
  for (const double delta : {-0.25, 0.0, 0.2}) {
    const double r = 0.15;
    const double torque = yawTorque(delta, 1.3, 0.6, r, 2.0, 2.0, 0.1, 0.8);
    auto state = navigation(1.3, 0.6, farol2_utils::rad2deg(r));
    state.attitude.yaw = 90.0;
    EXPECT_NEAR(allocator.compute(state, torque, Method::FLOW_MODEL).rudder_angle_rad,
      delta, 1e-10);
    state.attitude.yaw = -135.0;
    EXPECT_NEAR(allocator.compute(state, torque, Method::FLOW_MODEL).rudder_angle_rad,
      delta, 1e-10);
  }
}

TEST(RudderAllocator, ZeroTorqueCanRequireDeflectionToCancelSideslip)
{
  RudderAllocator allocator(-0.6, 0.6, 2.0, 1.0, 2.0, 0.0, 0.0);
  const auto result = allocator.compute(navigation(1.0, 0.2), 0.0, Method::FLOW_MODEL);
  EXPECT_NEAR(result.rudder_angle_rad, -std::atan2(0.2, 1.0), 1e-12);
  EXPECT_NEAR(yawTorque(result.rudder_angle_rad, 1.0, 0.2, 0.0, 2.0, 2.0, 0.0, 0.0),
    0.0, 1e-12);
}

TEST(RudderAllocator, FlowModelReturnsNeutralAtLowSpeedOrWithInvalidInputs)
{
  RudderAllocator allocator(-0.6, 0.6, 4.0, 1.0, 2.0, 0.1, 0.8);
  EXPECT_DOUBLE_EQ(allocator.compute(navigation(0.0), 1.0,
    Method::FLOW_MODEL).rudder_angle_rad, 0.0);
  EXPECT_DOUBLE_EQ(allocator.compute(navigation(0.01), 1.0,
    Method::FLOW_MODEL).rudder_angle_rad, 0.0);
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity()}) {
    EXPECT_DOUBLE_EQ(allocator.compute(navigation(bad), 1.0,
      Method::FLOW_MODEL).rudder_angle_rad, 0.0);
    EXPECT_DOUBLE_EQ(allocator.compute(navigation(1.0, bad), 1.0,
      Method::FLOW_MODEL).rudder_angle_rad, 0.0);
    EXPECT_DOUBLE_EQ(allocator.compute(navigation(1.0, 0.0, bad), 1.0,
      Method::FLOW_MODEL).rudder_angle_rad, 0.0);
    EXPECT_DOUBLE_EQ(allocator.compute(navigation(1.0), bad,
      Method::FLOW_MODEL).rudder_angle_rad, 0.0);
    EXPECT_DOUBLE_EQ(allocator.compute(navigation(1.0), bad).rudder_angle_rad, 0.0);
  }
}

TEST(RudderAllocator, ImpossibleFlowModelTorqueDoesNotProduceNaN)
{
  RudderAllocator allocator(-0.6, 0.6, 2.0, 1.0, 2.0, 0.1, 0.8);
  const auto result = allocator.compute(navigation(1.0, 1.0), -100.0, Method::FLOW_MODEL);
  EXPECT_DOUBLE_EQ(result.rudder_angle_rad, 0.0);
  EXPECT_TRUE(std::isfinite(result.rudder_x_body_drag));
}

TEST(RudderAllocator, RejectsInvalidConfigurationAndMethodSelections)
{
  EXPECT_EQ(RudderAllocator::parseMethod("fixed_gain"), Method::FIXED_GAIN);
  EXPECT_EQ(RudderAllocator::parseMethod("flow_model"), Method::FLOW_MODEL);
  EXPECT_THROW(RudderAllocator::parseMethod("flow"), std::invalid_argument);
  EXPECT_THROW(RudderAllocator(0.1, 0.6, 4.0, 1.0, 2.0, 0.0, 0.0), std::invalid_argument);
  EXPECT_THROW(RudderAllocator(-0.6, 0.6, 0.0, 1.0, 2.0, 0.0, 0.0), std::invalid_argument);
  EXPECT_THROW(RudderAllocator(-0.6, 0.6, 4.0, 1.0, 2.0, 0.0, 0.0, 0.0),
    std::invalid_argument);
  RudderAllocator legacy(-0.6, 0.6, 4.0, 1.0, 0.0, 0.0, 0.0);
  EXPECT_NO_THROW(legacy.validateMethod(Method::FIXED_GAIN));
  EXPECT_THROW(legacy.validateMethod(Method::FLOW_MODEL), std::invalid_argument);
  RudderAllocator flow_only(-0.6, 0.6, 4.0, 0.0, 2.0, 0.0, 0.0);
  EXPECT_NO_THROW(flow_only.validateMethod(Method::FLOW_MODEL));
  EXPECT_THROW(flow_only.validateMethod(Method::FIXED_GAIN), std::invalid_argument);
}
