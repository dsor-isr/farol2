#include <farol2_nav/filters/horizontal_ckf.hpp>
#include <farol2_nav/filters/sample_and_hold.hpp>
#include <farol2_nav/filters/water_velocity_predictor.hpp>

#include <GeographicLib/UTMUPS.hpp>
#include <gtest/gtest.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <vector>

using farol2_nav::filters::HorizontalCkfFilter;
using farol2_nav::filters::MeasurementSnapshot;
using farol2_nav::filters::State;

class HorizontalCkf : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  static rclcpp::Node::SharedPtr make_node(
    const std::vector<rclcpp::Parameter> & parameters = {})
  {
    static int sequence = 0;
    auto node = std::make_shared<rclcpp::Node>(
      "test_horizontal_ckf_" + std::to_string(sequence++),
      rclcpp::NodeOptions().parameter_overrides(parameters));
    node->declare_parameter<std::vector<std::string>>("measurements", std::vector<std::string>{});
    return node;
  }

  static State input()
  {
    State s;
    s.rotation_bn.setIdentity();
    s.utm_zone = 29;
    return s;
  }

  static void position(State & s, double north, double east = 500000.0)
  {
    s.northing = north;
    s.easting = east;
    s.position_updated = true;
  }

  static void ground(State & s, const Eigen::Vector3d & velocity)
  {
    s.velocity_over_ground_body = s.rotation_bn.transpose() * velocity;
    s.velocity_over_ground_updated = true;
  }

  static void water(State & s, const Eigen::Vector3d & velocity)
  {
    s.velocity_through_water_body = s.rotation_bn.transpose() * velocity;
    s.velocity_through_water_updated = true;
    s.water_velocity_measurement_age_s = 0.0;
  }
};

TEST_F(HorizontalCkf, PositionOnlyEstimatesVelocityWithoutWaterOrAttitude)
{
  auto node = make_node();
  HorizontalCkfFilter filter;
  filter.configure(*node);
  State s;
  for (int tick = 0; tick < 40; ++tick) {
    s = input();
    s.rotation_bn.setConstant(State::unavailable);
    position(s, 4200000.0 + 2.0 * tick);
    filter.compute(1.0, {}, s);
    // Allow one configured position standard deviation while velocity initializes.
    EXPECT_NEAR(s.northing, 4200000.0 + 2.0 * tick, tick < 10 ? 1.0 : 0.02);
    EXPECT_TRUE(s.current_velocity_ned.array().isNaN().all());
  }
  // Attitude becoming available allows the NED velocity estimate to be published in body axes.
  s = input();
  filter.compute(1.0, {}, s);
  EXPECT_NEAR(s.velocity_over_ground_body.x(), 2.0, 0.02);
  EXPECT_NEAR(s.velocity_over_ground_body.y(), 0.0, 0.02);
  EXPECT_NEAR(s.northing, 4200080.0, 0.2);
}

TEST_F(HorizontalCkf, DvlVelocityWorksBeforePositionAndPreservesDownAcrossAttitudeChanges)
{
  auto node = make_node();
  HorizontalCkfFilter filter;
  filter.configure(*node);
  State s = input();
  s.rotation_bn = (Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitX())).toRotationMatrix();
  const Eigen::Vector3d velocity(1.2, -0.4, 0.7);
  ground(s, velocity);
  filter.compute(0.1, {}, s);
  EXPECT_TRUE((s.rotation_bn * s.velocity_over_ground_body).isApprox(velocity, 1e-12));
  EXPECT_TRUE(std::isnan(s.northing));
  EXPECT_TRUE(std::isnan(s.current_velocity_ned.x()));

  s = input();
  s.rotation_bn = Eigen::AngleAxisd(-0.3, Eigen::Vector3d::UnitY()).toRotationMatrix();
  s.depth = 12.0;
  filter.compute(0.1, {}, s);
  EXPECT_TRUE((s.rotation_bn * s.velocity_over_ground_body).isApprox(velocity, 1e-12));
  EXPECT_DOUBLE_EQ(s.depth, 12.0);
  EXPECT_NEAR(s.course_over_ground, 341.565051, 1e-5);
}

TEST_F(HorizontalCkf, GnssPositionAndVelocityNavigateWithoutWater)
{
  auto node = make_node();
  HorizontalCkfFilter filter;
  filter.configure(*node);
  State s;
  for (int tick = 0; tick < 100; ++tick) {
    s = input();
    if (tick % 10 == 0) {
      position(s, 4200000.0 + 0.3 * tick, 500000.0 - 0.1 * tick);
      ground(s, Eigen::Vector3d(3.0, -1.0, 0.0));
    }
    filter.compute(0.1, {}, s);
    EXPECT_NEAR(s.northing, 4200000.0 + 0.3 * tick, 1e-6);
    EXPECT_NEAR(s.easting, 500000.0 - 0.1 * tick, 1e-6);
    EXPECT_NEAR(s.velocity_over_ground_body.x(), 3.0, 1e-9);
    EXPECT_TRUE(std::isnan(s.current_velocity_ned.x()));
  }
}

TEST_F(HorizontalCkf, PositionAndWaterObserveCurrentWithoutGroundVelocitySensor)
{
  for (bool modeled : {false, true}) {
    SCOPED_TRACE(modeled ? "modeled water" : "measured water");
    auto node = make_node();
    HorizontalCkfFilter filter;
    filter.configure(*node);
    State s;
    for (int tick = 0; tick < 500; ++tick) {
      s = input();
      if (modeled) {
        s.predicted_water_velocity_body << 2.0, 0.0, 0.0;
      } else {
        water(s, Eigen::Vector3d(2.0, 0.0, 0.0));
      }
      if (tick % 10 == 0) {
        position(s, 4200000.0 + 0.3 * tick, 500000.0 + 0.05 * tick);
      }
      filter.compute(0.1, {}, s);
    }
    EXPECT_NEAR(s.current_velocity_ned.x(), 1.0, 0.03);
    EXPECT_NEAR(s.current_velocity_ned.y(), 0.5, 0.03);
    EXPECT_NEAR(s.velocity_over_ground_body.x(), 3.0, 0.03);
    EXPECT_NEAR(s.northing, 4200149.7, 0.1);
  }
}

TEST_F(HorizontalCkf, MeasuredWaterExcludesModelAndEstimatesCurrentWithDvl)
{
  auto node_a = make_node();
  auto node_b = make_node();
  HorizontalCkfFilter with_model;
  HorizontalCkfFilter without_model;
  with_model.configure(*node_a);
  without_model.configure(*node_b);
  State a;
  for (int tick = 0; tick < 100; ++tick) {
    a = input();
    a.rotation_bn = (Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY())).toRotationMatrix();
    ground(a, Eigen::Vector3d(3.0, 0.5, -0.4));
    water(a, Eigen::Vector3d(2.0, -0.5, -0.4));
    State b = a;
    a.predicted_water_velocity_body << 50.0, -20.0, 0.0;
    with_model.compute(0.1, {}, a);
    without_model.compute(0.1, {}, b);
    EXPECT_TRUE(a.velocity_over_ground_body.isApprox(b.velocity_over_ground_body, 1e-12));
    EXPECT_TRUE(a.current_velocity_ned.isApprox(b.current_velocity_ned, 1e-12));
    EXPECT_TRUE(a.velocity_through_water_body.isApprox(b.velocity_through_water_body, 1e-12));
  }
  EXPECT_NEAR(a.current_velocity_ned.x(), 1.0, 0.01);
  EXPECT_NEAR(a.current_velocity_ned.y(), 1.0, 0.01);
  EXPECT_NEAR((a.rotation_bn * a.velocity_over_ground_body).z(), -0.4, 1e-12);
}

TEST_F(HorizontalCkf, PipelineHoldsMeasuredWaterThenFallsBackAndRecovers)
{
  auto node = make_node({
    {"plugins.horizontal_ckf.water_velocity_timeout", 0.5},
    {"plugins.water_velocity_predictor.init_u", 5.0},
    {"plugins.water_velocity_predictor.x_uu", 0.0}});
  farol2_nav::filters::SampleAndHoldFilter sample;
  farol2_nav::filters::WaterVelocityPredictor predictor;
  HorizontalCkfFilter filter;
  sample.configure(*node);
  predictor.configure(*node);
  filter.configure(*node);

  const auto tick = [&](const MeasurementSnapshot & m) {
      State s;
      sample.compute(0.1, m, s);
      predictor.compute(0.1, m, s);
      filter.compute(0.1, m, s);
      return s;
    };
  MeasurementSnapshot m;
  m.imu = std::make_shared<sensor_msgs::msg::Imu>();
  m.imu->orientation.w = 1.0;
  m.velocity_through_water = std::make_shared<geometry_msgs::msg::Vector3Stamped>();
  m.velocity_through_water->vector.x = 2.0;
  m.thruster_rpm = std::make_shared<farol2_interfaces::msg::ThrusterRPM>();
  m.thruster_rpm->rpm = {0.0};
  m.control_surface_angle = std::make_shared<farol2_interfaces::msg::ControlSurfaceAngle>();
  m.control_surface_angle->angle = {0.0};
  State s = tick(m);
  EXPECT_DOUBLE_EQ(s.velocity_through_water_body.x(), 2.0);
  EXPECT_DOUBLE_EQ(s.predicted_water_velocity_body.x(), 5.0);
  for (int i = 0; i < 4; ++i) {
    s = tick({});
    EXPECT_FALSE(s.velocity_through_water_updated);
    EXPECT_DOUBLE_EQ(s.velocity_through_water_body.x(), 2.0);
  }
  s = tick({});  // Boundary: age == timeout is still available.
  EXPECT_DOUBLE_EQ(s.velocity_through_water_body.x(), 2.0);
  s = tick({});
  EXPECT_DOUBLE_EQ(s.velocity_through_water_body.x(), 5.0);

  MeasurementSnapshot recovery;
  recovery.velocity_through_water = std::make_shared<geometry_msgs::msg::Vector3Stamped>();
  recovery.velocity_through_water->vector.x = 1.5;
  s = tick(recovery);
  EXPECT_TRUE(s.velocity_through_water_updated);
  EXPECT_DOUBLE_EQ(s.velocity_through_water_body.x(), 1.5);
  EXPECT_DOUBLE_EQ(s.water_velocity_measurement_age_s, 0.0);
}

TEST_F(HorizontalCkf, PipelineUsesModelFromStartupWhenWaterHasNeverBeenMeasured)
{
  auto node = make_node({
    {"plugins.water_velocity_predictor.init_u", 5.0},
    {"plugins.water_velocity_predictor.x_uu", 0.0}});
  farol2_nav::filters::SampleAndHoldFilter sample;
  farol2_nav::filters::WaterVelocityPredictor predictor;
  HorizontalCkfFilter filter;
  sample.configure(*node);
  predictor.configure(*node);
  filter.configure(*node);

  MeasurementSnapshot m;
  m.imu = std::make_shared<sensor_msgs::msg::Imu>();
  m.imu->orientation.w = 1.0;
  m.gnss = std::make_shared<sensor_msgs::msg::NavSatFix>();
  m.gnss->latitude = 38.0;
  m.gnss->longitude = -9.0;
  m.gnss->status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
  m.thruster_rpm = std::make_shared<farol2_interfaces::msg::ThrusterRPM>();
  m.thruster_rpm->rpm = {0.0};
  m.control_surface_angle = std::make_shared<farol2_interfaces::msg::ControlSurfaceAngle>();
  m.control_surface_angle->angle = {0.0};
  double initial_north = 0.0;
  for (int tick = 0; tick < 10; ++tick) {
    State s;
    sample.compute(0.1, m, s);
    if (tick == 0) {
      ASSERT_TRUE(std::isfinite(s.northing));
      initial_north = s.northing;
    }
    predictor.compute(0.1, m, s);
    filter.compute(0.1, m, s);
    EXPECT_FALSE(s.velocity_through_water_updated);
    EXPECT_TRUE(std::isinf(s.water_velocity_measurement_age_s));
    EXPECT_DOUBLE_EQ(s.velocity_through_water_body.x(), 5.0);
    EXPECT_DOUBLE_EQ(s.velocity_over_ground_body.x(), 5.0);
    EXPECT_NEAR(s.northing, initial_north + 0.5 * tick, 1e-8);
    m = MeasurementSnapshot{};
  }
}

TEST_F(HorizontalCkf, ThrusterOnlyPredictionUsesAllRpmsAndTfGeometryWithoutRudderFeedback)
{
  auto node = make_node({
    {"plugins.water_velocity_predictor.propulsion_model", "thrusters"},
    {"plugins.water_velocity_predictor.thruster_frames", std::vector<std::string>{"a", "b"}},
    {"plugins.water_velocity_predictor.thrust_curve_forward", std::vector<double>{1e-6, 0.0, 0.0}},
    {"plugins.water_velocity_predictor.thrust_curve_reverse", std::vector<double>{-1e-6, 0.0, 0.0}},
    {"plugins.water_velocity_predictor.m_u", 2.0},
    {"plugins.water_velocity_predictor.m_uv", 0.0},
    {"plugins.water_velocity_predictor.m_r", 1.0},
    {"plugins.water_velocity_predictor.x_u", 0.0},
    {"plugins.water_velocity_predictor.x_uu", 0.0},
    {"plugins.water_velocity_predictor.Y_v", 0.0},
    {"plugins.water_velocity_predictor.Y_vv", 0.0},
    {"plugins.water_velocity_predictor.damping", 0.0},
    {"plugins.water_velocity_predictor.damping_quadratic", 0.0}});
  node->declare_parameter<std::string>("frame_prefix", "predictor_test/");
  farol2_nav::filters::WaterVelocityPredictor predictor;
  HorizontalCkfFilter filter;
  predictor.configure(*node);
  filter.configure(*node);
  tf2_ros::StaticTransformBroadcaster broadcaster(*node);
  geometry_msgs::msg::TransformStamped a;
  a.header.stamp = node->now();
  a.header.frame_id = "predictor_test/base_link";
  a.child_frame_id = "predictor_test/a";
  a.transform.rotation.w = 1.0;
  auto b = a;
  b.child_frame_id = "predictor_test/b";
  b.transform.translation.x = 1.0;
  b.transform.rotation.w = std::sqrt(0.5);
  b.transform.rotation.z = std::sqrt(0.5);
  broadcaster.sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{a, b});

  State s;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  do {
    s = input();
    s.thruster_rpm = {1000.0, -1000.0};
    predictor.compute(0.1, {}, s);
    if (s.predicted_water_velocity_body.allFinite()) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  } while (std::chrono::steady_clock::now() < deadline);
  ASSERT_TRUE(s.predicted_water_velocity_body.allFinite());
  EXPECT_NEAR(s.predicted_water_velocity_body.x(), 0.05, 1e-12);
  EXPECT_NEAR(s.predicted_water_velocity_body.y(), -0.05, 1e-12);
  filter.compute(0.1, {}, s);
  EXPECT_TRUE(s.velocity_over_ground_body.isApprox(s.predicted_water_velocity_body, 1e-12));
  EXPECT_TRUE(std::isinf(s.water_velocity_measurement_age_s));

  s = input();
  s.thruster_rpm = {1000.0, -1000.0};
  predictor.compute(0.1, {}, s);
  // The yaw moment from the offset second thruster enters the next Coriolis term.
  EXPECT_NEAR(s.predicted_water_velocity_body.x(), 0.1005, 1e-12);
  EXPECT_NEAR(s.predicted_water_velocity_body.y(), -0.0995, 1e-12);

  s = input();
  s.thruster_rpm = {1000.0};
  predictor.compute(0.1, {}, s);
  EXPECT_TRUE(s.predicted_water_velocity_body.array().isNaN().all());
  s.thruster_rpm = {1000.0, State::unavailable};
  predictor.compute(0.1, {}, s);
  EXPECT_TRUE(s.predicted_water_velocity_body.array().isNaN().all());
}

TEST_F(HorizontalCkf, HeldVelocitiesAreNotFusedAgain)
{
  auto node_a = make_node();
  auto node_b = make_node();
  HorizontalCkfFilter held;
  HorizontalCkfFilter absent;
  held.configure(*node_a);
  absent.configure(*node_b);
  for (int tick = 0; tick < 20; ++tick) {
    State a = input();
    State b = input();
    if (tick == 0) {
      position(a, 4200000.0);
      ground(a, Eigen::Vector3d(2.0, 0.0, 0.0));
      water(a, Eigen::Vector3d(1.0, 0.0, 0.0));
      b = a;
    } else {
      a.velocity_over_ground_body << 2.0, 0.0, 0.0;
      a.velocity_through_water_body << 1.0, 0.0, 0.0;
      a.water_velocity_measurement_age_s = 0.1 * tick;
      if (tick == 9) {
        position(a, 4200004.0);
        position(b, 4200004.0);
      }
      if (tick == 15) {
        ground(a, Eigen::Vector3d(3.0, 0.0, 0.0));
        ground(b, Eigen::Vector3d(3.0, 0.0, 0.0));
      }
    }
    held.compute(0.1, {}, a);
    absent.compute(0.1, {}, b);
    EXPECT_NEAR(a.northing, b.northing, 1e-9);
    EXPECT_TRUE(a.velocity_over_ground_body.isApprox(b.velocity_over_ground_body, 1e-12));
    EXPECT_TRUE(a.current_velocity_ned.isApprox(b.current_velocity_ned, 1e-12));
  }
}

TEST_F(HorizontalCkf, GroundMeasurementsCorrectBadModelEvenAfterManyPredictionTicks)
{
  auto node = make_node({
    {"plugins.horizontal_ckf.measurement_noise_velocity_over_ground", 0.0001}});
  HorizontalCkfFilter filter;
  filter.configure(*node);
  State s;
  for (int tick = 0; tick < 200; ++tick) {
    s = input();
    s.predicted_water_velocity_body << 20.0, 0.0, 0.0;
    filter.compute(0.01, {}, s);
  }
  ground(s, Eigen::Vector3d(2.0, 0.0, 0.0));
  filter.compute(0.01, {}, s);
  EXPECT_NEAR(s.velocity_over_ground_body.x(), 2.0, 0.002);
  for (int tick = 0; tick < 100; ++tick) {
    s = input();
    s.predicted_water_velocity_body << 20.0, 0.0, 0.0;
    ground(s, Eigen::Vector3d(2.0, 0.0, 0.0));
    filter.compute(0.1, {}, s);
  }
  EXPECT_NEAR(s.velocity_over_ground_body.x(), 2.0, 0.002);
  EXPECT_NEAR(s.current_velocity_ned.x(), -18.0, 0.05);
}

TEST_F(HorizontalCkf, DeadReckonsBetweenFixesAndKeepsGeographicPositionConsistent)
{
  auto node = make_node({{"plugins.horizontal_ckf.utm_northp", false}});
  HorizontalCkfFilter filter;
  filter.configure(*node);
  State s = input();
  ground(s, Eigen::Vector3d(2.0, 1.0, 0.0));
  filter.compute(1.0, {}, s);
  s = input();
  position(s, 6000000.0);
  filter.compute(1.0, {}, s);
  for (int tick = 0; tick < 3; ++tick) {
    s = input();
    // Sample-and-hold still contains the original raw fix; it is not a new update.
    s.northing = 6000000.0;
    s.easting = 500000.0;
    filter.compute(1.0, {}, s);
  }
  EXPECT_NEAR(s.northing, 6000006.0, 1e-9);
  EXPECT_NEAR(s.easting, 500003.0, 1e-9);
  int zone;
  bool northp;
  double east;
  double north;
  GeographicLib::UTMUPS::Forward(s.latitude, s.longitude, zone, northp, east, north);
  EXPECT_FALSE(northp);
  EXPECT_EQ(zone, 29);
  EXPECT_NEAR(east, s.easting, 1e-6);
  EXPECT_NEAR(north, s.northing, 1e-6);
}

TEST_F(HorizontalCkf, InvalidAndDuplicateWaterSamplesDoNotRefreshAvailability)
{
  auto node = make_node();
  farol2_nav::filters::SampleAndHoldFilter sample;
  sample.configure(*node);
  MeasurementSnapshot m;
  m.velocity_through_water = std::make_shared<geometry_msgs::msg::Vector3Stamped>();
  m.velocity_through_water->header.stamp = node->now() - rclcpp::Duration::from_seconds(3.0);
  m.velocity_through_water->vector.x = 2.0;
  m.velocity_over_ground = std::make_shared<geometry_msgs::msg::Vector3Stamped>();
  m.velocity_over_ground->header.stamp = m.velocity_through_water->header.stamp;
  m.velocity_over_ground->vector.x = 3.0;
  State s;
  sample.compute(0.1, m, s);
  EXPECT_TRUE(s.velocity_over_ground_updated);
  EXPECT_TRUE(s.velocity_through_water_updated);
  EXPECT_GE(s.water_velocity_measurement_age_s, 3.0);
  const double age = s.water_velocity_measurement_age_s;
  sample.compute(0.1, m, s);
  EXPECT_FALSE(s.velocity_over_ground_updated);
  EXPECT_FALSE(s.velocity_through_water_updated);
  EXPECT_NEAR(s.water_velocity_measurement_age_s, age + 0.1, 1e-9);
  m.velocity_through_water->header.stamp = node->now();
  m.velocity_through_water->vector.x = State::unavailable;
  sample.compute(0.1, m, s);
  EXPECT_FALSE(s.velocity_through_water_updated);
  EXPECT_NEAR(s.water_velocity_measurement_age_s, age + 0.2, 1e-9);

  HorizontalCkfFilter filter;
  filter.configure(*node);
  s.rotation_bn.setIdentity();
  s.predicted_water_velocity_body << 5.0, 0.0, 0.0;
  filter.compute(0.1, {}, s);
  EXPECT_DOUBLE_EQ(s.velocity_through_water_body.x(), 5.0);
}

TEST_F(HorizontalCkf, ExpiredWaterWithoutModelDoesNotStopGroundNavigation)
{
  auto node = make_node();
  HorizontalCkfFilter filter;
  filter.configure(*node);
  State s = input();
  ground(s, Eigen::Vector3d(2.0, 0.0, 0.0));
  water(s, Eigen::Vector3d(1.0, 0.0, 0.0));
  filter.compute(0.1, {}, s);
  s = input();
  s.velocity_through_water_body << 1.0, 0.0, 0.0;
  s.water_velocity_measurement_age_s = 2.0;
  ground(s, Eigen::Vector3d(3.0, 0.0, 0.0));
  filter.compute(0.1, {}, s);
  EXPECT_TRUE(s.velocity_through_water_body.array().isNaN().all());
  EXPECT_NEAR(s.velocity_over_ground_body.x(), 3.0, 0.3);
  EXPECT_TRUE(s.current_velocity_ned.allFinite());
}

TEST_F(HorizontalCkf, RejectsInvalidUncertaintyConfiguration)
{
  auto node = make_node({{"plugins.horizontal_ckf.model_velocity_variance", -1.0}});
  HorizontalCkfFilter filter;
  EXPECT_THROW(filter.configure(*node), std::invalid_argument);
}

TEST_F(HorizontalCkf, OverwriteFlagsAreIndependentAndLiveChangesKeepInternalEstimates)
{
  // Exercise every combination against an estimator that always writes outputs.
  for (int mask = 0; mask < 8; ++mask) {
    SCOPED_TRACE(mask);
    const bool overwrite_position = (mask & 1) != 0;
    const bool overwrite_velocity = (mask & 2) != 0;
    const bool overwrite_current = (mask & 4) != 0;
    auto node = make_node({
      {"plugins.horizontal_ckf.overwrite_position", overwrite_position},
      {"plugins.horizontal_ckf.overwrite_velocity_over_ground", overwrite_velocity},
      {"plugins.horizontal_ckf.overwrite_current", overwrite_current}});
    auto reference_node = make_node();
    HorizontalCkfFilter filter;
    HorizontalCkfFilter reference;
    filter.configure(*node);
    reference.configure(*reference_node);

    for (int tick = 0; tick < 30; ++tick) {
      State s = input();
      s.northing = 4200000.0;
      s.easting = 500000.0;
      s.latitude = 38.0;
      s.longitude = -9.0;
      s.position_updated = tick == 0;
      ground(s, Eigen::Vector3d(2.0, 0.5, 0.25));
      water(s, Eigen::Vector3d(1.0, -0.5, 0.25));
      s.course_over_ground = 277.0;
      s.current_velocity_ned << -8.0, -7.0, 4.0;
      const State incoming = s;
      State expected = s;
      reference.compute(0.1, {}, expected);
      filter.compute(0.1, {}, s);

      const State & position_output = overwrite_position ? expected : incoming;
      EXPECT_DOUBLE_EQ(s.northing, position_output.northing);
      EXPECT_DOUBLE_EQ(s.easting, position_output.easting);
      EXPECT_DOUBLE_EQ(s.latitude, position_output.latitude);
      EXPECT_DOUBLE_EQ(s.longitude, position_output.longitude);
      EXPECT_EQ(s.utm_zone, position_output.utm_zone);
      const State & velocity_output = overwrite_velocity ? expected : incoming;
      EXPECT_TRUE(s.velocity_over_ground_body.isApprox(velocity_output.velocity_over_ground_body));
      EXPECT_DOUBLE_EQ(s.course_over_ground, velocity_output.course_over_ground);
      const State & current_output = overwrite_current ? expected : incoming;
      EXPECT_TRUE(s.current_velocity_ned.isApprox(current_output.current_velocity_ned));
    }

    // Turn every output on live; estimation must have continued while hidden.
    const auto result = node->set_parameters_atomically({
      {"plugins.horizontal_ckf.overwrite_position", true},
      {"plugins.horizontal_ckf.overwrite_velocity_over_ground", true},
      {"plugins.horizontal_ckf.overwrite_current", true}});
    ASSERT_TRUE(result.successful) << result.reason;
    State s = input();
    State expected = s;
    reference.compute(0.1, {}, expected);
    filter.compute(0.1, {}, s);
    EXPECT_DOUBLE_EQ(s.northing, expected.northing);
    EXPECT_DOUBLE_EQ(s.easting, expected.easting);
    EXPECT_DOUBLE_EQ(s.latitude, expected.latitude);
    EXPECT_DOUBLE_EQ(s.longitude, expected.longitude);
    EXPECT_TRUE(s.velocity_over_ground_body.isApprox(expected.velocity_over_ground_body));
    EXPECT_DOUBLE_EQ(s.course_over_ground, expected.course_over_ground);
    EXPECT_TRUE(s.current_velocity_ned.isApprox(expected.current_velocity_ned));

    // Turning them off live must immediately restore pass-through, including NaNs.
    ASSERT_TRUE(node->set_parameters_atomically({
      {"plugins.horizontal_ckf.overwrite_position", false},
      {"plugins.horizontal_ckf.overwrite_velocity_over_ground", false},
      {"plugins.horizontal_ckf.overwrite_current", false}}).successful);
    s = input();
    filter.compute(0.1, {}, s);
    EXPECT_TRUE(std::isnan(s.northing));
    EXPECT_TRUE(std::isnan(s.easting));
    EXPECT_TRUE(std::isnan(s.latitude));
    EXPECT_TRUE(std::isnan(s.longitude));
    EXPECT_TRUE(s.velocity_over_ground_body.array().isNaN().all());
    EXPECT_TRUE(std::isnan(s.course_over_ground));
    EXPECT_TRUE(s.current_velocity_ned.array().isNaN().all());
  }
}
