#include <rudder_allocator.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <farol2_utils/angles.hpp>

RudderAllocator::RudderAllocator(
  double rudder_angle_min_rad,
  double rudder_angle_max_rad,
  double rudder_cm_distance,
  double k_s,
  double k_l,
  double k_d0,
  double k_d1,
  double min_flow_speed)
: rudder_angle_min_(rudder_angle_min_rad),
  rudder_angle_max_(rudder_angle_max_rad),
  rudder_cm_distance_(rudder_cm_distance),
  k_s_(k_s),
  k_l_(k_l),
  k_d0_(k_d0),
  k_d1_(k_d1),
  min_flow_speed_(min_flow_speed)
{
  if (!std::isfinite(rudder_angle_min_) || !std::isfinite(rudder_angle_max_) ||
    rudder_angle_min_ >= rudder_angle_max_ || rudder_angle_min_ > 0.0 ||
    rudder_angle_max_ < 0.0) {
    throw std::invalid_argument("Rudder limits must be finite, ordered, and include zero");
  }
  if (!std::isfinite(rudder_cm_distance_) || rudder_cm_distance_ <= 0.0 ||
    !std::isfinite(min_flow_speed_) || min_flow_speed_ <= 0.0) {
    throw std::invalid_argument("Rudder distance and min_flow_speed must be finite and positive");
  }
}

RudderAllocator::Method RudderAllocator::parseMethod(const std::string & name)
{
  if (name == "fixed_gain") {return Method::FIXED_GAIN;}
  if (name == "flow_model") {return Method::FLOW_MODEL;}
  throw std::invalid_argument("allocation.rudder.method must be fixed_gain or flow_model");
}

void RudderAllocator::validateMethod(Method method) const
{
  if (method == Method::FIXED_GAIN) {
    if (!std::isfinite(k_s_) || k_s_ <= 0.0) {
      throw std::invalid_argument("fixed_gain requires a finite, positive allocation.model.K_s");
    }
  } else if (!std::isfinite(k_l_) || k_l_ <= 0.0 ||
    !std::isfinite(k_d0_) || k_d0_ < 0.0 || !std::isfinite(k_d1_) || k_d1_ < 0.0) {
    throw std::invalid_argument(
      "flow_model requires finite K_L > 0 and K_D0/K_D1 >= 0; configure them before startup");
  }
}

RudderAllocationResult RudderAllocator::compute(
  const farol2_interfaces::msg::NavigationState & nav_state,
  double tau_r,
  Method method) const
{
  validateMethod(method);
  RudderAllocationResult result;
  if (!std::isfinite(tau_r)) {return result;}

  const double u = nav_state.velocity_through_water.x;
  const double v = nav_state.velocity_through_water.y;
  const double r = farol2_utils::deg2rad(nav_state.angular_velocity.z);
  // The rudder is l metres aft: omega x position adds -r*l to local sway.
  // Work in body axes so absolute heading never enters the flow calculation.
  const double lateral_flow = v - r * rudder_cm_distance_;
  const double v_sq = u * u + lateral_flow * lateral_flow;
  const bool valid_flow = std::isfinite(u) && std::isfinite(v) && std::isfinite(r) &&
    std::isfinite(v_sq) && v_sq > 0.0;

  double delta;
  if (method == Method::FIXED_GAIN) {
    delta = tau_r / (k_s_ * rudder_cm_distance_ * 1.75);
  } else {
    if (!valid_flow || std::sqrt(v_sq) < min_flow_speed_) {return result;}
    delta = solveDeltaFromTau(tau_r, std::atan2(lateral_flow, u), v_sq);
  }
  if (!std::isfinite(delta)) {return result;}
  result.rudder_angle_rad = std::clamp(delta, rudder_angle_min_, rudder_angle_max_);

  if (valid_flow) {
    result.gamma = std::atan2(lateral_flow, u);
    result.flow_to_rudder_angle =
      farol2_utils::wrapToPi(result.rudder_angle_rad + result.gamma);
    const double lift = k_l_ * result.flow_to_rudder_angle * v_sq;
    const double drag = (k_d0_ + k_d1_ * std::pow(result.flow_to_rudder_angle, 2)) * v_sq;
    const double surge_drag = drag * std::cos(result.gamma) - lift * std::sin(result.gamma);
    if (std::isfinite(surge_drag)) {result.rudder_x_body_drag = surge_drag;}
  }

  return result;
}

double RudderAllocator::solveDeltaFromTau(double tau_r, double gamma, double v_sq) const
{
  const double eps = 1e-12;

  const double a = k_d1_ * std::sin(gamma);
  const double b = k_l_ * std::cos(gamma);
  const double c = k_d0_ * std::sin(gamma) - tau_r / (rudder_cm_distance_ * v_sq);

  if (std::abs(a) < eps) {
    // Fall back to the linear equation when the quadratic term vanishes.
    if (std::abs(b) < eps) {
      return 0.0;
    }

    const double alpha = -c / b;
    return alpha - gamma;
  }

  double discriminant = b * b - 4.0 * a * c;
  if (discriminant < 0.0 && discriminant > -1e-12) {
    discriminant = 0.0;
  }

  if (!std::isfinite(discriminant) || discriminant < 0.0) {
    return 0.0;
  }

  const double sign_b = (b >= 0.0) ? 1.0 : -1.0;
  // This quadratic form avoids cancellation when b and sqrt(discriminant) are close.
  const double q = -0.5 * (b + sign_b * std::sqrt(discriminant));

  double alpha1;
  double alpha2;
  if (std::abs(q) < eps) {
    alpha1 = (-b + std::sqrt(discriminant)) / (2.0 * a);
    alpha2 = (-b - std::sqrt(discriminant)) / (2.0 * a);
  } else {
    alpha1 = q / a;
    alpha2 = c / q;
  }

  const double d1 = alpha1 - gamma;
  const double d2 = alpha2 - gamma;
  return (std::abs(d1) <= std::abs(d2)) ? d1 : d2;
}
