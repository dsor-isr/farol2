#include <gtest/gtest.h>

#include <farol2_nav/filters/water_velocity_predictor.hpp>
#include <farol2_nav/filters/current_estimator.hpp>
#include <farol2_nav/filters/sample_and_hold.hpp>
#include <farol2_nav/filters/yaw_rate_ekf.hpp>

#include <farol2_interfaces/msg/navigation_state.hpp>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

using farol2_nav::filters::MeasurementSnapshot;
using farol2_nav::filters::State;

class MissingInputs : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_missing_inputs");
    node->declare_parameter<std::vector<std::string>>("measurements", std::vector<std::string>{});
  }

  std::shared_ptr<rclcpp::Node> node;
};

TEST_F(MissingInputs, MissingWaterVelocityStaysUnknownAndMeasuredZeroIsHeld)
{
  farol2_nav::filters::SampleAndHoldFilter filter;
  filter.configure(*node);
  State state;
  filter.compute(0.1, {}, state);
  EXPECT_TRUE(std::isnan(state.velocity_through_water_body.x()));
  EXPECT_TRUE(std::isnan(state.rotation_bn(0, 0)));
  EXPECT_TRUE(std::isnan(state.course_over_ground));
  EXPECT_TRUE(std::isnan(state.altitude_wgs84));

  MeasurementSnapshot measurements;
  measurements.velocity_through_water =
    std::make_shared<geometry_msgs::msg::Vector3Stamped>();
  filter.compute(0.1, measurements, state);
  EXPECT_TRUE(state.velocity_through_water_body.isZero());
  measurements.velocity_through_water->vector.x = State::unavailable;
  filter.compute(0.1, measurements, state);
  EXPECT_TRUE(state.velocity_through_water_body.isZero());
  filter.compute(0.1, {}, state);
  EXPECT_TRUE(state.velocity_through_water_body.isZero());
}

TEST_F(MissingInputs, InvalidPositionDoesNotInitializeOrCountAsFresh)
{
  node = std::make_shared<rclcpp::Node>("test_missing_inputs",
    rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter(
      "plugins.sample_and_hold.initializer_measurements", std::vector<std::string>{"gnss"})}));
  node->declare_parameter<std::vector<std::string>>("measurements", std::vector<std::string>{});
  farol2_nav::filters::SampleAndHoldFilter filter;
  filter.configure(*node);
  MeasurementSnapshot measurements;
  measurements.gnss = std::make_shared<sensor_msgs::msg::NavSatFix>();
  measurements.gnss->latitude = State::unavailable;
  State state;
  filter.compute(0.1, measurements, state);
  EXPECT_FALSE(filter.initialized());
  measurements.gnss->latitude = 38.0;
  measurements.gnss->longitude = -9.0;
  measurements.gnss->altitude = 12.5;
  measurements.gnss->status.status = 4;  // RTK fixed, matching the simulator.
  filter.compute(0.1, measurements, state);
  ASSERT_TRUE(filter.initialized());
  EXPECT_TRUE(state.position_updated);
  EXPECT_TRUE(std::isfinite(state.northing));
  EXPECT_DOUBLE_EQ(state.altitude_wgs84, 12.5);
  measurements.gnss->altitude = State::unavailable;
  filter.compute(0.1, measurements, state);
  EXPECT_TRUE(state.position_updated);
  EXPECT_DOUBLE_EQ(state.altitude_wgs84, 12.5);
  measurements.gnss->status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
  filter.compute(0.1, measurements, state);
  EXPECT_FALSE(state.position_updated);
  EXPECT_TRUE(std::isfinite(state.northing));
}

TEST_F(MissingInputs, GnssFixQualityFollowsTheReceiverAndExpires)
{
  using NavigationState = farol2_interfaces::msg::NavigationState;
  farol2_nav::filters::SampleAndHoldFilter filter;
  filter.configure(*node);
  State state;
  filter.compute(0.1, {}, state);
  EXPECT_EQ(state.gnss_fix_quality, NavigationState::GNSS_FIX_UNKNOWN);

  MeasurementSnapshot measurements;
  measurements.gnss = std::make_shared<sensor_msgs::msg::NavSatFix>();
  measurements.gnss->latitude = 38.0;
  measurements.gnss->longitude = -9.0;
  for (const int8_t quality : {NavigationState::GNSS_FIX_STANDALONE,
      NavigationState::GNSS_FIX_RTK_FLOAT, NavigationState::GNSS_FIX_RTK_FIXED})
  {
    measurements.gnss->status.status = quality;
    filter.compute(0.1, measurements, state);
    EXPECT_EQ(state.gnss_fix_quality, quality);
    EXPECT_TRUE(state.position_updated);
  }

  // The last quality is kept between messages, but not when they stop.
  for (int i = 0; i < 15; ++i) {filter.compute(0.1, {}, state);}
  EXPECT_EQ(state.gnss_fix_quality, NavigationState::GNSS_FIX_RTK_FIXED);
  for (int i = 0; i < 10; ++i) {filter.compute(0.1, {}, state);}
  EXPECT_EQ(state.gnss_fix_quality, NavigationState::GNSS_FIX_UNKNOWN);
  EXPECT_TRUE(std::isfinite(state.latitude));

  // Losing the fix shows at once, while the position is held.
  measurements.gnss->status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
  filter.compute(0.1, measurements, state);
  EXPECT_EQ(state.gnss_fix_quality, NavigationState::GNSS_FIX_NONE);
  EXPECT_FALSE(state.position_updated);
  EXPECT_TRUE(std::isfinite(state.latitude));
}

TEST_F(MissingInputs, ImuOrientationAndRateAreAcceptedIndependently)
{
  farol2_nav::filters::SampleAndHoldFilter filter;
  filter.configure(*node);
  MeasurementSnapshot measurements;
  measurements.imu = std::make_shared<sensor_msgs::msg::Imu>();
  measurements.imu->orientation_covariance[0] = -1.0;
  State state;
  filter.compute(0.1, measurements, state);
  EXPECT_TRUE(state.angular_velocity.isZero());
  EXPECT_TRUE(std::isnan(state.attitude.z()));
  measurements.imu->orientation_covariance[0] = 0.0;
  measurements.imu->orientation.w = 1.0;
  measurements.imu->angular_velocity_covariance[0] = -1.0;
  filter.compute(0.1, measurements, state);
  EXPECT_TRUE(state.rotation_bn.isIdentity());
  EXPECT_TRUE(state.angular_velocity.isZero());
}

TEST_F(MissingInputs, WaterVelocityPredictorWaitsForBothActuators)
{
  farol2_nav::filters::WaterVelocityPredictor filter;
  filter.configure(*node);
  State state;
  filter.compute(0.1, {}, state);
  EXPECT_TRUE(std::isnan(state.velocity_through_water_body.x()));
  state.thruster_rpm = {0.0};
  filter.compute(0.1, {}, state);
  EXPECT_TRUE(std::isnan(state.velocity_through_water_body.x()));
  state.control_surface_angle = {0.0};
  filter.compute(0.1, {}, state);
  EXPECT_TRUE(state.velocity_through_water_body.isZero());
}

TEST_F(MissingInputs, CurrentEstimatorWaitsForWaterVelocityAndRecovers)
{
  farol2_nav::filters::CurrentEstimatorFilter filter;
  filter.configure(*node);
  State state;
  state.northing = 100.0;
  state.easting = 200.0;
  state.position_updated = true;
  state.rotation_bn.setIdentity();
  filter.compute(0.1, {}, state);
  EXPECT_TRUE(std::isnan(state.current_velocity_ned.x()));
  state.velocity_through_water_body.setZero();
  filter.compute(0.1, {}, state);
  EXPECT_TRUE(state.current_velocity_ned.isZero());
  state.position_updated = false;
  state.northing = State::unavailable;
  filter.compute(0.1, {}, state);
  EXPECT_TRUE(state.current_velocity_ned.allFinite());
}

TEST_F(MissingInputs, YawEstimatorPreservesMeasurementUntilInputsAreAvailable)
{
  farol2_nav::filters::YawRateEkfFilter filter;
  filter.configure(*node);
  State state;
  state.angular_velocity.z() = 2.0;
  state.attitude.z() = 0.0;
  state.control_surface_angle = {0.0};
  filter.compute(0.1, {}, state);
  EXPECT_DOUBLE_EQ(state.angular_velocity.z(), 2.0);
  state.velocity_through_water_body.setZero();
  filter.compute(0.1, {}, state);
  EXPECT_TRUE(std::isfinite(state.angular_velocity.z()));
  EXPECT_NE(state.angular_velocity.z(), 2.0);
}
