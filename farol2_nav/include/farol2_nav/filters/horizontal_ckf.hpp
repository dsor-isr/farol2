#pragma once

#include <farol2_nav/filters/base_filter.hpp>

namespace farol2_nav
{
namespace filters
{

// Horizontal position, ground velocity and water current in NED.
class HorizontalCkfFilter : public BaseFilter
{
public:
  std::string name() const override {return "horizontal_ckf";}
  void configure(rclcpp::Node & node) override;
  void compute(double dt_s, const MeasurementSnapshot & measurements, State & state) override;

private:
  using Vector6 = Eigen::Matrix<double, 6, 1>;
  using Matrix6 = Eigen::Matrix<double, 6, 6>;
  using Observation = Eigen::Matrix<double, 2, 6>;

  void correct(const Eigen::Vector2d & z, const Observation & h, double variance);
  void initialize_block(int offset, const Eigen::Vector2d & value, double variance);
  void write_state(State & state, const Eigen::Vector3d & water_ned);

  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters_{};
  Vector6 x_{Vector6::Zero()};  // [north, east, ground_north, ground_east, current_north, current_east]
  Matrix6 p_{Matrix6::Identity()};
  bool position_initialized_{false};
  bool velocity_initialized_{false};
  bool current_initialized_{false};
  bool water_measurement_seen_{false};
  int utm_zone_{-1};
  bool utm_northp_{true};
  double ground_down_{0.0};
  bool ground_down_measured_{false};

  double q_pos_{0.1};
  double q_velocity_{0.2};
  double q_current_{0.01};
  double r_pos_{1.0};
  double r_ground_{0.01};
  double r_water_{0.01};
  double model_velocity_variance_{1.0};
  double p0_pos_{25.0};
  double water_velocity_timeout_{1.0};
};

}  // namespace filters
}  // namespace farol2_nav
