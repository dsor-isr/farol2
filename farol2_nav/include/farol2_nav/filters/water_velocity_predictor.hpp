#pragma once

#include <farol2_nav/filters/base_filter.hpp>

#include <geometry_msgs/msg/vector3.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace farol2_nav
{
namespace filters
{

// Predicts body-frame velocity through water from actuator inputs using a vehicle dynamics model.
class WaterVelocityPredictor : public BaseFilter
{
public:
  std::string name() const override { return "water_velocity_predictor"; }
  void configure(rclcpp::Node & node) override;
  void compute(double dt_s, const MeasurementSnapshot & measurements, State & state) override;

private:
  double get_tau_r(double control_surface_angle_rad, double u, double v, double r) const;
  bool get_thruster_wrench(const State & state, Eigen::Vector3d & tau);

  // Thruster-only vehicles use all RPM feedback and the existing TF geometry.
  bool thruster_only_{false};
  std::string base_frame_{"base_link"};
  std::vector<std::string> thruster_frames_{};
  Eigen::Vector3d thrust_curve_forward_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d thrust_curve_reverse_{Eigen::Vector3d::Zero()};
  Eigen::Matrix<double, 6, Eigen::Dynamic> allocation_matrix_{};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_{};
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{};
  rclcpp::Clock::SharedPtr clock_{};
  rclcpp::Logger logger_{rclcpp::get_logger("water_velocity_predictor")};

  // Surge/sway model parameters.
  double rpm_min_{-2000.0};
  double rpm_max_{2000.0};
  double rpm_rate_limit_{200.0};
  double rho_{1025.0};
  double prop_pitch_{0.381};
  double prop_diameter_{0.4318};
  double k_t_bp_{0.061461915};
  double m_u_{3100.0};
  double m_uv_{-2.967651};
  double m_v_{3102.967651};
  double x_u_{0.0};
  double x_uu_{-96.2270};
  double Y_v_{-500.0};
  double Y_vv_{-1500.0};

  // Yaw model / rudder-to-torque parameters.
  double m_r_{88.478840};
  double damping_linear_{14.334052};
  double damping_quadratic_{260.675031};
  double rudder_cm_distance_{4.0};
  double control_surface_angle_limit_rad_{0.6283185307179586};
  double K_L_{1.398093};
  double K_D0_{0.000575};
  double K_D1_{0.520834};
  double torque_bias_{0.0};

  // Optional initial conditions.
  double init_u_{0.0};
  double init_v_{0.0};
  double init_r_{0.0};

  // Runtime model state.
  bool initialized_{false};
  double rpm_command_{0.0};
  double control_surface_angle_rad_{0.0};
  double rpm_model_state_{0.0};
  double u_model_{0.0};
  double v_model_{0.0};
  double r_model_{0.0};

  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr uvr_pub_{};
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr tau_pub_{};
  geometry_msgs::msg::Vector3 uvr_msg_{};
  geometry_msgs::msg::Vector3 tau_msg_{};
};

}  // namespace filters
}  // namespace farol2_nav
