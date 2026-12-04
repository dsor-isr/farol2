#include <farol2_nav/filters/horizontal_ckf.hpp>

#include <farol2_utils/angles.hpp>
#include <GeographicLib/UTMUPS.hpp>

#include <cmath>
#include <stdexcept>

namespace farol2_nav
{
namespace filters
{

void HorizontalCkfFilter::configure(rclcpp::Node & node)
{
  const auto noise = [&node](const std::string & key, double value, bool allow_zero = false) {
      const auto name = "plugins.horizontal_ckf." + key;
      const double result = node.declare_parameter<double>(name, value);
      if (!std::isfinite(result) || (allow_zero ? result < 0.0 : result <= 0.0)) {
        throw std::invalid_argument(name + (allow_zero ? " must be finite and >= 0" :
                " must be finite and > 0"));
      }
      return result;
    };

  q_pos_ = noise("process_noise_pos", 0.1, true);
  q_velocity_ = noise("process_noise_velocity", 0.2, true);
  q_current_ = noise("process_noise_current", 0.01, true);
  r_pos_ = noise("measurement_noise_pos", 1.0);
  r_ground_ = noise("measurement_noise_velocity_over_ground", 0.01);
  r_water_ = noise("measurement_noise_velocity_through_water", 0.01);
  model_velocity_variance_ = noise("model_velocity_variance", 1.0);
  p0_pos_ = noise("init_cov_pos", 25.0);
  const double p0_velocity = noise("init_cov_velocity", 1.0);
  const double p0_current = noise("init_cov_current", 1.0);
  water_velocity_timeout_ = noise("water_velocity_timeout", 1.0, true);
  const double current_speed = noise("init_current_speed", 0.0, true);
  const double current_direction = node.declare_parameter<double>(
    "plugins.horizontal_ckf.init_current_direction", 0.0);
  if (!std::isfinite(current_direction)) {
    throw std::invalid_argument("plugins.horizontal_ckf.init_current_direction must be finite");
  }
  utm_northp_ = node.declare_parameter<bool>("plugins.horizontal_ckf.utm_northp", true);
  node.declare_parameter<bool>("plugins.horizontal_ckf.overwrite_position", true);
  node.declare_parameter<bool>("plugins.horizontal_ckf.overwrite_velocity_over_ground", true);
  node.declare_parameter<bool>("plugins.horizontal_ckf.overwrite_current", true);
  parameters_ = node.get_node_parameters_interface();

  x_.setZero();
  x_(4) = current_speed * std::cos(farol2_utils::deg2rad(current_direction));
  x_(5) = current_speed * std::sin(farol2_utils::deg2rad(current_direction));
  p_.setZero();
  p_.diagonal() << p0_pos_, p0_pos_, p0_velocity, p0_velocity, p0_current, p0_current;
}

void HorizontalCkfFilter::initialize_block(
  int offset, const Eigen::Vector2d & value, double variance)
{
  x_.segment<2>(offset) = value;
  p_.middleRows<2>(offset).setZero();
  p_.middleCols<2>(offset).setZero();
  p_.block<2, 2>(offset, offset) = variance * Eigen::Matrix2d::Identity();
}

void HorizontalCkfFilter::correct(
  const Eigen::Vector2d & z, const Observation & h, double variance)
{
  const Eigen::Matrix2d r = variance * Eigen::Matrix2d::Identity();
  const Eigen::Matrix2d innovation_covariance = h * p_ * h.transpose() + r;
  const Eigen::Matrix<double, 6, 2> k =
    innovation_covariance.ldlt().solve(h * p_).transpose();
  x_ += k * (z - h * x_);
  const Matrix6 a = Matrix6::Identity() - k * h;
  // Joseph form preserves a positive covariance through successive sensor updates.
  p_ = a * p_ * a.transpose() + k * r * k.transpose();
  p_ = (0.5 * (p_ + p_.transpose())).eval();
}

void HorizontalCkfFilter::compute(double dt_s, const MeasurementSnapshot &, State & s)
{
  if (!std::isfinite(dt_s) || dt_s <= 0.0) {
    return;
  }

  // sample_and_hold has already applied sensor mounting and lever-arm corrections.
  const bool attitude_valid = s.rotation_bn.allFinite();
  const bool measured_water = s.velocity_through_water_body.allFinite() &&
    std::isfinite(s.water_velocity_measurement_age_s) &&
    s.water_velocity_measurement_age_s >= 0.0 &&
    s.water_velocity_measurement_age_s <= water_velocity_timeout_;
  const bool modeled_water = !measured_water && s.predicted_water_velocity_body.allFinite();
  Eigen::Vector3d water_body = Eigen::Vector3d::Constant(State::unavailable);
  if (measured_water) {
    water_body = s.velocity_through_water_body;
  } else if (modeled_water) {
    water_body = s.predicted_water_velocity_body;
  }
  Eigen::Vector3d water_ned = Eigen::Vector3d::Constant(State::unavailable);
  if (attitude_valid && water_body.allFinite()) {
    water_ned = s.rotation_bn * water_body;
  }
  const bool ground_update = attitude_valid && s.velocity_over_ground_body.allFinite() &&
    (s.velocity_over_ground_updated || !velocity_initialized_);
  Eigen::Vector3d ground_ned = Eigen::Vector3d::Constant(State::unavailable);
  if (ground_update) {
    ground_ned = s.rotation_bn * s.velocity_over_ground_body;
    ground_down_ = ground_ned.z();
    ground_down_measured_ = true;
  }

  // Position integrates the previous ground-velocity estimate. Without a water
  // source, ground velocity and current follow independent random walks.
  Matrix6 f = Matrix6::Identity();
  if (position_initialized_) {
    x_.head<2>() += dt_s * x_.segment<2>(2);
    f.block<2, 2>(0, 2) = dt_s * Eigen::Matrix2d::Identity();
  }
  Vector6 process_noise;
  process_noise << q_pos_, q_pos_, q_velocity_, q_velocity_, q_current_, q_current_;
  Matrix6 q = (process_noise * dt_s).asDiagonal();

  if (modeled_water && water_ned.allFinite()) {
    // Model output is a process input, not a sensor fused repeatedly at timer rate.
    // Its variance is injected at every prediction, so it cannot become arbitrarily
    // confident simply because the pipeline runs faster than the real sensors.
    x_.segment<2>(2) = water_ned.head<2>() + x_.tail<2>();
    f.block<2, 2>(2, 2).setZero();
    f.block<2, 2>(2, 4).setIdentity();
    q.block<2, 2>(2, 2) += model_velocity_variance_ * Eigen::Matrix2d::Identity();
    velocity_initialized_ = true;
    current_initialized_ = true;
  }
  p_ = f * p_ * f.transpose() + q;

  const bool position_available = std::isfinite(s.northing) && std::isfinite(s.easting);
  if (position_available && (s.position_updated || !position_initialized_)) {
    const Eigen::Vector2d position(s.northing, s.easting);
    const bool northp = std::isfinite(s.latitude) ? s.latitude >= 0.0 : utm_northp_;
    if (!position_initialized_ || s.utm_zone != utm_zone_ || northp != utm_northp_) {
      initialize_block(0, position, p0_pos_);
      position_initialized_ = true;
    } else {
      Observation h = Observation::Zero();
      h.block<2, 2>(0, 0).setIdentity();
      correct(position, h, r_pos_);
      // Successive position fixes can estimate velocity without any water input.
      velocity_initialized_ = true;
    }
    utm_zone_ = s.utm_zone;
    utm_northp_ = northp;
  }

  if (measured_water && water_ned.allFinite() &&
    (s.velocity_through_water_updated || !water_measurement_seen_))
  {
    if (!velocity_initialized_) {
      x_.segment<2>(2) = water_ned.head<2>() + x_.tail<2>();
      Matrix6 f_water = Matrix6::Identity();
      f_water.block<2, 2>(2, 2).setZero();
      f_water.block<2, 2>(2, 4).setIdentity();
      p_ = f_water * p_ * f_water.transpose();
      p_.block<2, 2>(2, 2) += r_water_ * Eigen::Matrix2d::Identity();
      velocity_initialized_ = true;
    } else {
      Observation h = Observation::Zero();
      h.block<2, 2>(0, 2).setIdentity();
      h.block<2, 2>(0, 4) = -Eigen::Matrix2d::Identity();
      correct(water_ned.head<2>(), h, r_water_);
    }
    water_measurement_seen_ = true;
    current_initialized_ = true;
  }

  if (ground_update) {
    if (!velocity_initialized_) {
      initialize_block(2, ground_ned.head<2>(), r_ground_);
      velocity_initialized_ = true;
    } else {
      Observation h = Observation::Zero();
      h.block<2, 2>(0, 2).setIdentity();
      correct(ground_ned.head<2>(), h, r_ground_);
    }
  }

  // Only the selected water source is exposed to subsequent pipeline stages.
  s.velocity_through_water_body = water_body;
  write_state(s, water_ned);
}

void HorizontalCkfFilter::write_state(State & s, const Eigen::Vector3d & water_ned)
{
  // These switches affect only pipeline output. Read them each tick so changing
  // a ROS parameter takes effect without restarting or resetting the estimator.
  const bool overwrite_position =
    parameters_->get_parameter("plugins.horizontal_ckf.overwrite_position").as_bool();
  const bool overwrite_velocity =
    parameters_->get_parameter("plugins.horizontal_ckf.overwrite_velocity_over_ground").as_bool();
  const bool overwrite_current =
    parameters_->get_parameter("plugins.horizontal_ckf.overwrite_current").as_bool();
  if (overwrite_position && position_initialized_) {
    s.northing = x_(0);
    s.easting = x_(1);
    s.utm_zone = utm_zone_;
    try {
      GeographicLib::UTMUPS::Reverse(
        utm_zone_, utm_northp_, s.easting, s.northing, s.latitude, s.longitude);
    } catch (const GeographicLib::GeographicErr &) {
      s.latitude = State::unavailable;
      s.longitude = State::unavailable;
    }
  }
  if (overwrite_velocity && velocity_initialized_) {
    if (s.rotation_bn.allFinite()) {
      // Preserve measured NED down velocity when the vehicle pitches or rolls.
      // Otherwise use water down under the horizontal-current assumption, or zero
      // when no vertical velocity is available (horizontal navigation only).
      const double down = ground_down_measured_ ? ground_down_ :
        (water_ned.allFinite() ? water_ned.z() : 0.0);
      s.velocity_over_ground_body =
        s.rotation_bn.transpose() * Eigen::Vector3d(x_(2), x_(3), down);
    }
    s.course_over_ground = x_.segment<2>(2).norm() > 1e-9 ?
      farol2_utils::rad2deg(farol2_utils::wrapTo2Pi(std::atan2(x_(3), x_(2)))) :
      State::unavailable;
  }
  if (overwrite_current && current_initialized_) {
    s.current_velocity_ned << x_(4), x_(5), 0.0;
  }
}

}  // namespace filters
}  // namespace farol2_nav
