#pragma once

#include <Eigen/Dense>

#include <cstdint>
#include <limits>
#include <vector>

#include <sensor_msgs/msg/nav_sat_status.hpp>

namespace farol2_nav
{
namespace filters
{

// Internal state mirrors NavigationState fields to keep mapping direct and cheap.
struct State
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  static constexpr double unavailable = std::numeric_limits<double>::quiet_NaN();

  // True only when sample-and-hold accepts a position measurement this tick.
  bool position_updated{false};
  bool velocity_over_ground_updated{false};
  bool velocity_through_water_updated{false};
  double water_velocity_measurement_age_s{std::numeric_limits<double>::infinity()};

  // Position
  double latitude{unavailable};
  double longitude{unavailable};
  double northing{unavailable};
  double easting{unavailable};
  int32_t utm_zone{0};
  // NavigationState GNSS_FIX_* value of the last GNSS message.
  int8_t gnss_fix_quality{sensor_msgs::msg::NavSatStatus::STATUS_UNKNOWN};

  // Vertical information
  double depth{unavailable};
  double altimeter{unavailable};
  double altitude_wgs84{unavailable};
  double altitude_local_datum_altitude{unavailable};

  // Velocities
  Eigen::Vector3d velocity_over_ground_body{Eigen::Vector3d::Constant(unavailable)};
  Eigen::Vector3d velocity_through_water_body{Eigen::Vector3d::Constant(unavailable)};
  // Separate model output so a predictor cannot destroy the measured water velocity.
  Eigen::Vector3d predicted_water_velocity_body{Eigen::Vector3d::Constant(unavailable)};
  double course_over_ground{unavailable};
  Eigen::Vector3d current_velocity_ned{Eigen::Vector3d::Constant(unavailable)};

  // Attitude as roll/pitch/yaw [deg] for convenience.
  Eigen::Vector3d attitude{Eigen::Vector3d::Constant(unavailable)};
  // Rotation from body frame to NED frame.
  Eigen::Matrix3d rotation_bn{Eigen::Matrix3d::Constant(unavailable)};
  Eigen::Vector3d angular_velocity{Eigen::Vector3d::Constant(unavailable)};

  // Actuator states
  std::vector<double> thruster_rpm{};
  std::vector<double> control_surface_angle{};
};

}  // namespace filters
}  // namespace farol2_nav
