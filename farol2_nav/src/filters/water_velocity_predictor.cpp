#include <farol2_nav/filters/water_velocity_predictor.hpp>

#include <farol2_utils/angles.hpp>
#include <farol2_utils/parameter_utils.hpp>
#include <farol2_utils/validation.hpp>
#include <thruster_geometry.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace farol2_nav
{
namespace filters
{

void WaterVelocityPredictor::configure(rclcpp::Node & node)
{
  uvr_pub_ = node.create_publisher<geometry_msgs::msg::Vector3>(
    "water_velocity_predictor/uvr", rclcpp::QoS(10));
  tau_pub_ = node.create_publisher<geometry_msgs::msg::Vector3>(
    "water_velocity_predictor/tau", rclcpp::QoS(10));

  rpm_min_ = node.declare_parameter<double>("plugins.water_velocity_predictor.rpm_min", -2000.0);
  rpm_max_ = node.declare_parameter<double>("plugins.water_velocity_predictor.rpm_max", 2000.0);
  rpm_rate_limit_ = node.declare_parameter<double>("plugins.water_velocity_predictor.rpm_rate_limit", 200.0);
  rho_ = node.declare_parameter<double>("plugins.water_velocity_predictor.rho", 1025.0);
  prop_pitch_ = node.declare_parameter<double>("plugins.water_velocity_predictor.prop_pitch", 0.381);
  prop_diameter_ = node.declare_parameter<double>("plugins.water_velocity_predictor.prop_diameter", 0.4318);
  k_t_bp_ = node.declare_parameter<double>("plugins.water_velocity_predictor.k_t_bp", 0.061461915);
  m_u_ = node.declare_parameter<double>("plugins.water_velocity_predictor.m_u", 3100.0);
  if (m_u_ <= 0.0) {
    throw std::invalid_argument("plugins.water_velocity_predictor.m_u must be > 0");
  }
  m_uv_ = node.declare_parameter<double>("plugins.water_velocity_predictor.m_uv", -2.967651);
  m_v_ = m_u_ - m_uv_;
  if (m_v_ <= 0.0) {
    throw std::invalid_argument("plugins.water_velocity_predictor.m_v (computed as m_u - m_uv) must be > 0");
  }
  x_u_ = node.declare_parameter<double>("plugins.water_velocity_predictor.x_u", 0.0);
  x_uu_ = node.declare_parameter<double>("plugins.water_velocity_predictor.x_uu", -96.2270);
  Y_v_ = node.declare_parameter<double>("plugins.water_velocity_predictor.Y_v", -500.0);
  Y_vv_ = node.declare_parameter<double>("plugins.water_velocity_predictor.Y_vv", -1500.0);

  m_r_ = node.declare_parameter<double>("plugins.water_velocity_predictor.m_r", 88.478840);
  if (std::abs(m_r_) < 1e-9) {
    throw std::invalid_argument("plugins.water_velocity_predictor.m_r must satisfy |m_r| >= 1e-9");
  }
  damping_linear_ = node.declare_parameter<double>("plugins.water_velocity_predictor.damping", 14.334052);
  damping_quadratic_ =
    node.declare_parameter<double>("plugins.water_velocity_predictor.damping_quadratic", 260.675031);
  rudder_cm_distance_ = node.declare_parameter<double>("plugins.water_velocity_predictor.rudder_arm", 4.0);
  const double control_surface_angle_limit_deg =
    node.declare_parameter<double>(
      "plugins.water_velocity_predictor.control_surface_angle_limit_deg", 36.0);
  control_surface_angle_limit_rad_ =
    farol2_utils::deg2rad(std::abs(control_surface_angle_limit_deg));
  K_L_ = node.declare_parameter<double>("plugins.water_velocity_predictor.K_L", 1.398093);
  K_D0_ = node.declare_parameter<double>("plugins.water_velocity_predictor.K_D0", 0.000575);
  K_D1_ = node.declare_parameter<double>("plugins.water_velocity_predictor.K_D1", 0.520834);
  torque_bias_ = node.declare_parameter<double>("plugins.water_velocity_predictor.torque_bias", 0.0);

  init_u_ = node.declare_parameter<double>("plugins.water_velocity_predictor.init_u", 0.0);
  init_v_ = node.declare_parameter<double>("plugins.water_velocity_predictor.init_v", 0.0);
  init_r_ = node.declare_parameter<double>("plugins.water_velocity_predictor.init_r", 0.0);

  const std::string propulsion_model = node.declare_parameter<std::string>(
    "plugins.water_velocity_predictor.propulsion_model", "propeller_rudder");
  if (propulsion_model != "propeller_rudder" && propulsion_model != "thrusters") {
    throw std::invalid_argument(
            "plugins.water_velocity_predictor.propulsion_model must be propeller_rudder or thrusters");
  }
  thruster_only_ = propulsion_model == "thrusters";
  if (thruster_only_) {
    thruster_frames_ = node.declare_parameter<std::vector<std::string>>(
      "plugins.water_velocity_predictor.thruster_frames", std::vector<std::string>{});
    farol2_utils::requireNonEmpty(thruster_frames_, "water_velocity_predictor.thruster_frames");
    farol2_utils::requireUnique(thruster_frames_, "water_velocity_predictor.thruster_frames");
    thrust_curve_forward_ = farol2_utils::declareVector3Parameter(
      node, "plugins.water_velocity_predictor.thrust_curve_forward");
    thrust_curve_reverse_ = farol2_utils::declareVector3Parameter(
      node, "plugins.water_velocity_predictor.thrust_curve_reverse");
    std::string prefix;
    node.get_parameter_or<std::string>("frame_prefix", prefix, "");
    base_frame_ = prefix + "base_link";
    for (auto & frame : thruster_frames_) {
      if (frame.rfind(prefix, 0) != 0) {
        frame = prefix + frame;
      }
    }
    clock_ = node.get_clock();
    logger_ = node.get_logger();
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(clock_);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(
      *tf_buffer_, node.get_node_base_interface(), node.get_node_logging_interface(),
      node.get_node_parameters_interface(), node.get_node_topics_interface());
  }

  initialized_ = false;
  rpm_command_ = 0.0;
  control_surface_angle_rad_ = 0.0;
  rpm_model_state_ = 0.0;
}

bool WaterVelocityPredictor::get_thruster_wrench(const State & s, Eigen::Vector3d & tau)
{
  if (s.thruster_rpm.size() != thruster_frames_.size() ||
    !std::all_of(s.thruster_rpm.begin(), s.thruster_rpm.end(),
    [](double rpm) {return std::isfinite(rpm);}))
  {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000,
      "Water-velocity prediction needs one finite RPM per configured thruster (%zu).",
      thruster_frames_.size());
    return false;
  }
  if (allocation_matrix_.cols() == 0) {
    std::vector<ThrusterGeometry> geometry;
    if (!buildThrusterGeometryFromTF(
        *tf_buffer_, *clock_, logger_, base_frame_, thruster_frames_, geometry))
    {
      return false;
    }
    allocation_matrix_ = buildThrustAllocationMatrix(geometry);
  }
  Eigen::VectorXd forces(s.thruster_rpm.size());
  for (size_t i = 0; i < s.thruster_rpm.size(); ++i) {
    // RPM is measured shaft feedback: actuator lag has already occurred upstream.
    const double rpm = std::clamp(s.thruster_rpm[i], rpm_min_, rpm_max_);
    const auto & curve = rpm > 0.0 ? thrust_curve_forward_ : thrust_curve_reverse_;
    forces(i) = rpm == 0.0 ? 0.0 : curve(0) * rpm * rpm + curve(1) * std::abs(rpm) + curve(2);
  }
  const Eigen::Matrix<double, 6, 1> wrench = allocation_matrix_ * forces;
  tau << wrench(0), wrench(1), wrench(5);
  return tau.allFinite();
}

double WaterVelocityPredictor::get_tau_r(
  double control_surface_angle_rad,
  double u,
  double v,
  double r) const
{
  const double delta_rud =
    std::clamp(
      control_surface_angle_rad,
      -control_surface_angle_limit_rad_,
      control_surface_angle_limit_rad_);

  Eigen::Vector2d V_s;
  V_s(0) = u;
  V_s(1) = v - r * rudder_cm_distance_;

  const double gamma = farol2_utils::wrapToPi(std::atan2(V_s(1), V_s(0)));
  const double alpha = farol2_utils::wrapToPi(delta_rud + gamma);
  const double V_sq = V_s.squaredNorm();

  const double lift = K_L_ * alpha * V_sq;
  const double drag = (K_D0_ + K_D1_ * alpha * alpha) * V_sq;

  return rudder_cm_distance_ * (lift * std::cos(gamma) + drag * std::sin(gamma));
}

void WaterVelocityPredictor::compute(double dt_s, const MeasurementSnapshot &, State & s)
{
  // Sample-and-hold supplies accepted actuator inputs, including between messages.
  if (!std::isfinite(dt_s) || dt_s <= 0.0 ||
    s.thruster_rpm.empty() || !std::isfinite(s.thruster_rpm.front()) ||
    (!thruster_only_ && (s.control_surface_angle.empty() ||
    !std::isfinite(s.control_surface_angle.front()))))
  {
    return;
  }
  const double dt = dt_s;

  rpm_command_ = std::clamp(s.thruster_rpm.front(), rpm_min_, rpm_max_);

  if (!initialized_) {
    rpm_model_state_ = rpm_command_;
    u_model_ = init_u_;
    v_model_ = init_v_;
    r_model_ = init_r_;
    initialized_ = true;
  }

  double tau_u = 0.0;
  double tau_v = 0.0;
  double tau_r = 0.0;
  if (thruster_only_) {
    Eigen::Vector3d tau;
    if (!get_thruster_wrench(s, tau)) {
      return;
    }
    tau_u = tau(0);
    tau_v = tau(1);
    tau_r = tau(2);
  } else {
    const double max_rpm_step = std::max(0.0, rpm_rate_limit_) * dt;
    rpm_model_state_ =
      std::clamp(rpm_command_, rpm_model_state_ - max_rpm_step, rpm_model_state_ + max_rpm_step);

    const double rps = rpm_model_state_ / 60.0;
    if (std::abs(rps * prop_pitch_) >= 1e-6) {
      tau_u = 2.0 * rho_ * rps * rps * std::pow(prop_diameter_, 4.0) *
        k_t_bp_ * (1.0 - u_model_ / (rps * prop_pitch_));
      if (rpm_model_state_ < 0.0) {
        tau_u = -tau_u;
      }
    }
    control_surface_angle_rad_ = farol2_utils::deg2rad(s.control_surface_angle.front());
    tau_r = get_tau_r(control_surface_angle_rad_, u_model_, v_model_, r_model_);
  }

  const double u_dot =
    (1.0 / m_u_) * (tau_u + m_v_ * v_model_ * r_model_ + x_u_ * u_model_ + x_uu_ * std::abs(u_model_) * u_model_);
  const double v_dot =
    (1.0 / m_v_) * (tau_v - m_u_ * u_model_ * r_model_ + Y_v_ * v_model_ + Y_vv_ * std::abs(v_model_) * v_model_);
  const double r_abs = std::abs(r_model_);
  const double r_dot =
    (tau_r + torque_bias_ + m_uv_ * u_model_ * v_model_ - damping_linear_ * r_model_ -
    damping_quadratic_ * r_model_ * r_abs) / m_r_;

  u_model_ += dt * u_dot;
  v_model_ += dt * v_dot;
  r_model_ += dt * r_dot;

  // Keep the prediction separate from the sensor channel. horizontal_ckf selects
  // it only when the last measured water velocity has expired (or never existed).
  const Eigen::Vector3d vtw_body(u_model_, v_model_, 0.0);
  s.predicted_water_velocity_body = vtw_body;
  if (!s.velocity_through_water_body.allFinite()) {
    s.velocity_through_water_body = vtw_body;
  }
  // s.angular_velocity(2) = farol2_utils::rad2deg(r_model_);

  uvr_msg_.x = u_model_;
  uvr_msg_.y = v_model_;
  uvr_msg_.z = r_model_;
  uvr_pub_->publish(uvr_msg_);

  tau_msg_.x = tau_u;
  tau_msg_.y = tau_r;
  tau_msg_.z = farol2_utils::rad2deg(r_model_);
  tau_pub_->publish(tau_msg_);
}

}  // namespace filters
}  // namespace farol2_nav
