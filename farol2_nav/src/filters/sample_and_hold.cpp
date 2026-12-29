#include <farol2_nav/filters/sample_and_hold.hpp>

#include <farol2_utils/angles.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_eigen/tf2_eigen.hpp>

#include <algorithm>
#include <cmath>
#include <GeographicLib/UTMUPS.hpp>

namespace
{
// Without a GNSS message for this long, the fix quality is unknown.
constexpr double GNSS_TIMEOUT_S = 2.0;

// An exactly colocated sensor does not require attitude for its position offset.
bool position_offset(
  const Eigen::Isometry3d & transform, const Eigen::Matrix3d & rotation,
  Eigen::Vector3d & offset)
{
  offset.setZero();
  if (transform.translation().isZero(0.0)) {
    return true;
  }
  if (!rotation.allFinite()) {
    return false;
  }
  offset = rotation * transform.translation();
  return offset.allFinite();
}

bool finite_array(const std::vector<double> & values)
{
  return !values.empty() && std::all_of(values.begin(), values.end(),
    [](double value) { return std::isfinite(value); });
}
}  // namespace

namespace farol2_nav
{
namespace filters
{

void SampleAndHoldFilter::configure(rclcpp::Node & node)
{
  std::vector<std::string> subscribed_measurements;
  node.get_parameter("measurements", subscribed_measurements);
  initializer_measurements_ = node.declare_parameter<std::vector<std::string>>(
    "plugins.sample_and_hold.initializer_measurements",
    subscribed_measurements);
  received_initializer_measurements_.clear();
  initialized_ = initializer_measurements_.empty();
  frame_prefix_ = node.declare_parameter<std::string>("frame_prefix", "");
  base_frame_ = frame_prefix_ + "base_link";
  static_tf_lookup_ = std::make_unique<farol2_utils::StaticTransformLookup>(node);
  clock_ = node.get_clock();
}

bool SampleAndHoldFilter::has_initializer_measurement(const std::string & name) const
{
  return std::find(initializer_measurements_.begin(), initializer_measurements_.end(), name) !=
    initializer_measurements_.end();
}

void SampleAndHoldFilter::mark_received(const std::string & name)
{
  if (!has_initializer_measurement(name)) {
    return;
  }

  const auto it = std::find(
    received_initializer_measurements_.begin(),
    received_initializer_measurements_.end(),
    name);
  if (it == received_initializer_measurements_.end()) {
    received_initializer_measurements_.push_back(name);
  }
}

bool SampleAndHoldFilter::all_initializer_measurements_received() const
{
  return received_initializer_measurements_.size() >= initializer_measurements_.size();
}

void SampleAndHoldFilter::compute(double dt_s, const MeasurementSnapshot & m, State & s)
{
  s_.position_updated = false;
  s_.velocity_over_ground_updated = false;
  s_.velocity_through_water_updated = false;
  if (std::isfinite(dt_s) && dt_s > 0.0) {
    s_.water_velocity_measurement_age_s += dt_s;
    gnss_age_s_ += dt_s;
  }
  // Report the quality even without a valid position: the position is held, the quality is not.
  if (m.gnss != nullptr) {
    gnss_age_s_ = 0.0;
    s_.gnss_fix_quality = m.gnss->status.status;
  } else if (gnss_age_s_ > GNSS_TIMEOUT_S) {
    s_.gnss_fix_quality = sensor_msgs::msg::NavSatStatus::STATUS_UNKNOWN;
  }
  if (m.imu != nullptr) {
    const auto & T_base_sensor =
      static_tf_lookup_->lookup(base_frame_, m.imu->header.frame_id);

    Eigen::Quaterniond q_ns;
    tf2::fromMsg(m.imu->orientation, q_ns);
    const Eigen::Matrix3d rotation_bs = T_base_sensor.rotation();
    const bool valid_orientation = m.imu->orientation_covariance[0] != -1.0 &&
      q_ns.coeffs().allFinite() && std::isfinite(q_ns.norm()) && q_ns.norm() > 1e-12;
    if (valid_orientation) {
      const Eigen::Matrix3d rotation_ns = q_ns.normalized().toRotationMatrix();

      s_.rotation_bn = rotation_ns * rotation_bs.transpose();

      const tf2::Matrix3x3 r_bn_tf(
        s_.rotation_bn(0, 0), s_.rotation_bn(0, 1), s_.rotation_bn(0, 2),
        s_.rotation_bn(1, 0), s_.rotation_bn(1, 1), s_.rotation_bn(1, 2),
        s_.rotation_bn(2, 0), s_.rotation_bn(2, 1), s_.rotation_bn(2, 2));

      double roll_rad = 0.0;
      double pitch_rad = 0.0;
      double yaw_rad = 0.0;
      r_bn_tf.getRPY(roll_rad, pitch_rad, yaw_rad);
      s_.attitude(0) = farol2_utils::rad2deg(roll_rad);
      s_.attitude(1) = farol2_utils::rad2deg(pitch_rad);
      s_.attitude(2) = farol2_utils::rad2deg(yaw_rad);
    }

    const Eigen::Vector3d angular_velocity_sensor(
      m.imu->angular_velocity.x,
      m.imu->angular_velocity.y,
      m.imu->angular_velocity.z);
    const bool valid_angular_velocity = m.imu->angular_velocity_covariance[0] != -1.0 &&
      angular_velocity_sensor.allFinite();
    if (valid_angular_velocity) {
      const Eigen::Vector3d angular_velocity_body = rotation_bs * angular_velocity_sensor;
      s_.angular_velocity(0) = farol2_utils::rad2deg(angular_velocity_body(0));
      s_.angular_velocity(1) = farol2_utils::rad2deg(angular_velocity_body(1));
      s_.angular_velocity(2) = farol2_utils::rad2deg(angular_velocity_body(2));
    }
    if (valid_orientation && valid_angular_velocity) {
      mark_received("imu");
    }
  }

  if (m.gnss != nullptr) {
    const auto & T_base_sensor =
      static_tf_lookup_->lookup(base_frame_, m.gnss->header.frame_id);

    Eigen::Vector3d sensor_offset_ned;
    if (m.gnss->status.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX &&
      std::isfinite(m.gnss->latitude) && std::isfinite(m.gnss->longitude) &&
      m.gnss->latitude >= -90.0 && m.gnss->latitude <= 90.0 &&
      m.gnss->longitude >= -180.0 && m.gnss->longitude <= 180.0 &&
      position_offset(T_base_sensor, s_.rotation_bn, sensor_offset_ned))
    {
      int zone = 0;
      bool northp = true;
      double easting = 0.0;
      double northing = 0.0;
      GeographicLib::UTMUPS::Forward(m.gnss->latitude, m.gnss->longitude, zone, northp, easting, northing);

      // Horizontal position does not depend on GNSS altitude availability.
      const Eigen::Vector3d sensor_position_ned(northing, easting, 0.0);
      const Eigen::Vector3d base_position_ned = sensor_position_ned - sensor_offset_ned;

      s_.northing = base_position_ned(0);
      s_.easting = base_position_ned(1);
      s_.utm_zone = static_cast<int32_t>(zone);

      double latitude = 0.0;
      double longitude = 0.0;
      GeographicLib::UTMUPS::Reverse(zone, northp, s_.easting, s_.northing, latitude, longitude);
      s_.latitude = latitude;
      s_.longitude = longitude;
      if (std::isfinite(m.gnss->altitude)) {
        // Convert sensor altitude to base_link altitude using the down offset.
        s_.altitude_wgs84 = m.gnss->altitude + sensor_offset_ned.z();
      }
      s_.position_updated = true;
      mark_received("gnss");
    }
  }

  if (m.utm_ned != nullptr) {
    const auto & T_base_sensor =
      static_tf_lookup_->lookup(base_frame_, m.utm_ned->header.frame_id);

    Eigen::Vector3d sensor_offset_ned;
    const double zone = m.utm_ned->vector.z;
    if (std::isfinite(m.utm_ned->vector.x) && std::isfinite(m.utm_ned->vector.y) &&
      std::isfinite(zone) && zone >= 0.0 && zone <= 60.0 && std::floor(zone) == zone &&
      position_offset(T_base_sensor, s_.rotation_bn, sensor_offset_ned))
    {
      const Eigen::Vector3d sensor_position_ned(
        m.utm_ned->vector.x,
        m.utm_ned->vector.y,
        0.0);
      const Eigen::Vector3d base_position_ned = sensor_position_ned - sensor_offset_ned;
      s_.northing = base_position_ned(0);
      s_.easting = base_position_ned(1);
      s_.utm_zone = static_cast<int32_t>(m.utm_ned->vector.z);
      s_.position_updated = true;
      mark_received("utm_ned");
    }
  }

  if (m.velocity_over_ground != nullptr) {
    const int64_t stamp_ns = rclcpp::Time(m.velocity_over_ground->header.stamp).nanoseconds();
    const auto & T_base_sensor =
      static_tf_lookup_->lookup(base_frame_, m.velocity_over_ground->header.frame_id);

    const Eigen::Matrix3d rotation_bs = T_base_sensor.rotation();
    const Eigen::Vector3d sensor_offset_body = T_base_sensor.translation();
    const Eigen::Vector3d angular_velocity_body = farol2_utils::deg2rad(1.0) * s_.angular_velocity;
    const Eigen::Vector3d velocity_sensor(
      m.velocity_over_ground->vector.x,
      m.velocity_over_ground->vector.y,
      m.velocity_over_ground->vector.z);
    if ((stamp_ns == 0 || stamp_ns > last_ground_velocity_stamp_ns_) &&
      velocity_sensor.allFinite() &&
      (sensor_offset_body.isZero(0.0) || angular_velocity_body.allFinite()))
    {
      s_.velocity_over_ground_body = rotation_bs * velocity_sensor;
      if (!sensor_offset_body.isZero(0.0)) {
        s_.velocity_over_ground_body -= angular_velocity_body.cross(sensor_offset_body);
      }
      s_.velocity_over_ground_updated = true;
      if (stamp_ns != 0) {
        last_ground_velocity_stamp_ns_ = stamp_ns;
      }
      mark_received("velocity_over_ground");
    }
  }

  if (m.velocity_through_water != nullptr) {
    const int64_t stamp_ns = rclcpp::Time(m.velocity_through_water->header.stamp).nanoseconds();
    const auto & T_base_sensor =
      static_tf_lookup_->lookup(base_frame_, m.velocity_through_water->header.frame_id);

    const Eigen::Matrix3d rotation_bs = T_base_sensor.rotation();
    const Eigen::Vector3d sensor_offset_body = T_base_sensor.translation();
    const Eigen::Vector3d angular_velocity_body = farol2_utils::deg2rad(1.0) * s_.angular_velocity;
    const Eigen::Vector3d velocity_sensor(
      m.velocity_through_water->vector.x,
      m.velocity_through_water->vector.y,
      m.velocity_through_water->vector.z);
    if ((stamp_ns == 0 || stamp_ns > last_water_velocity_stamp_ns_) &&
      velocity_sensor.allFinite() &&
      (sensor_offset_body.isZero(0.0) || angular_velocity_body.allFinite()))
    {
      s_.velocity_through_water_body = rotation_bs * velocity_sensor;
      if (!sensor_offset_body.isZero(0.0)) {
        s_.velocity_through_water_body -= angular_velocity_body.cross(sensor_offset_body);
      }
      s_.velocity_through_water_updated = true;
      if (stamp_ns != 0) {
        last_water_velocity_stamp_ns_ = stamp_ns;
      }
      // Zero-stamped messages use arrival time; stamped messages retain their source age.
      s_.water_velocity_measurement_age_s = stamp_ns == 0 ? 0.0 :
        std::max(0.0, static_cast<double>(clock_->now().nanoseconds() - stamp_ns) * 1e-9);
      mark_received("velocity_through_water");
    }
  }

  if (m.depth != nullptr) {
    const auto & T_base_sensor =
      static_tf_lookup_->lookup(base_frame_, m.depth->header.frame_id);

    Eigen::Vector3d sensor_offset_ned;
    if (std::isfinite(m.depth->depth) &&
      position_offset(T_base_sensor, s_.rotation_bn, sensor_offset_ned))
    {
      s_.depth = m.depth->depth - sensor_offset_ned(2);
      mark_received("depth");
    }
  }

  if (m.altimeter != nullptr && std::isfinite(m.altimeter->range) &&
    m.altimeter->range >= m.altimeter->min_range &&
    m.altimeter->range <= m.altimeter->max_range)
  {
    mark_received("altimeter");
    s_.altimeter = m.altimeter->range;
  }

  if (m.control_surface_angle != nullptr && finite_array(m.control_surface_angle->angle)) {
    mark_received("control_surface_angle");
    s_.control_surface_angle = m.control_surface_angle->angle;
  }

  if (m.thruster_rpm != nullptr && finite_array(m.thruster_rpm->rpm)) {
    mark_received("thruster_rpm");
    s_.thruster_rpm = m.thruster_rpm->rpm;
  }

  if (!initialized_ && all_initializer_measurements_received()) {
    initialized_ = true;
  }

  if (initialized_) {
    s = s_;
  }
}

}  // namespace filters
}  // namespace farol2_nav
