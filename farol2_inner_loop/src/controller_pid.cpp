#include "farol2_inner_loop/controller_pid.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <farol2_utils/angles.hpp>

namespace farol_control {

void ControllerPID::configure(double kp, double ki, double kd, 
                              double kffv_lin, double kffv_sq, double kffa, 
                              double tau_min, double tau_max,
                              bool delta_implementation, 
                              bool wrapToPi,
                              double state_rate_diff_wc) {
  if (!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd) ||
      !std::isfinite(kffv_lin) || !std::isfinite(kffv_sq) || !std::isfinite(kffa) ||
      !std::isfinite(tau_min) || !std::isfinite(tau_max) || tau_min >= tau_max ||
      !std::isfinite(state_rate_diff_wc) || state_rate_diff_wc <= 0.0) {
    throw std::invalid_argument("Invalid PID gains, output limits or derivative cutoff");
  }
  /* Set parameters */
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
  kffv_lin_ = kffv_lin;
  kffv_sq_ = kffv_sq;
  kffa_ = kffa;
  tau_min_ = tau_min;
  tau_max_ = tau_max;
  wrapToPi_ = wrapToPi;
  delta_implementation_ = delta_implementation;
  state_rate_diff_wc_ = std::max(state_rate_diff_wc, 1e-6);
  configured_ = true;
  reset();
}

// overloads for being able to use less parameters 
void ControllerPID::configure(double kp, double ki, double kd, double kffv_lin, double kffv_sq,
                              double kffa, double tau_min, double tau_max, bool delta_implementation, bool wrapToPi) {
  configure(kp, ki, kd, kffv_lin, kffv_sq, kffa, tau_min, tau_max, delta_implementation, wrapToPi, 1.0);
}
void ControllerPID::configure(double kp, double ki, double kd, double kffv_lin, double kffv_sq,
                              double kffa, double tau_min, double tau_max, bool wrapToPi) {
  configure(kp, ki, kd, kffv_lin, kffv_sq, kffa, tau_min, tau_max, true, wrapToPi, 1.0);
}

void ControllerPID::configure(double kp, double ki, double kd, double tau_min, double tau_max, bool delta_implementation, bool wrapToPi) {
  configure(kp, ki, kd, 0.0, 0.0, 0.0, tau_min, tau_max, delta_implementation, wrapToPi, 1.0);
}
void ControllerPID::configure(double kp, double ki, double kd, double tau_min, double tau_max, bool wrapToPi) {
  configure(kp, ki, kd, 0.0, 0.0, 0.0, tau_min, tau_max, true, wrapToPi, 1.0);
}

double ControllerPID::differentiateState(double state, double dt) {
  if (dt <= 0.0) {
    return 0.0;
  }

  const double state_delta = wrapToPi_ ? farol2_utils::wrapToPi(state - state_prev_) : (state - state_prev_);

  if (first_it_) {
    state_rate_diff_prev_ = 0.0;
    return 0.0;
  }

  // Tustin discretization of H(s) = w*s/(s + w):
  // y[k] = alpha*y[k-1] + beta*(x[k]-x[k-1]),
  // alpha = (2 - w*dt)/(2 + w*dt), beta = 2*w/(2 + w*dt).
  const double denom = 2.0 + state_rate_diff_wc_ * dt;
  const double alpha = (2.0 - state_rate_diff_wc_ * dt) / denom;
  const double beta = (2.0 * state_rate_diff_wc_) / denom;
  const double state_rate = alpha * state_rate_diff_prev_ + beta * state_delta;
  state_rate_diff_prev_ = state_rate;
  return state_rate;
}

double ControllerPID::callController(double state, double state_ref, double dref, double ddref, double dt) {
  return callController(state, state_ref, std::numeric_limits<double>::quiet_NaN(), dref, ddref, dt);
}

double ControllerPID::callController(double state, double state_ref, double state_rate,
                                     double dref, double ddref, double dt) {
  if (!configured_ || !std::isfinite(state) || !std::isfinite(state_ref) ||
      !std::isfinite(dref) || !std::isfinite(ddref) || !std::isfinite(dt) || dt <= 0.0 ||
      std::isinf(state_rate)) return 0.0;
  // Keep the differentiator current even while measured rates are available,
  // so a NaN rate can fall back without stale derivative history.
  const double estimated_rate = differentiateState(state, dt);
  return callControllerImpl(state, state_ref,
    std::isnan(state_rate) ? estimated_rate : state_rate, dref, ddref, dt);
}

// Delta implementation for PID
double ControllerPID::callControllerImpl(double state, double state_ref, double state_rate,
                                         double dref, double ddref, double dt) {
  if (!configured_ || !std::isfinite(dt) || dt <= 0.0 ||
      !std::isfinite(state) || !std::isfinite(state_ref) || !std::isfinite(state_rate) ||
      !std::isfinite(dref) || !std::isfinite(ddref)) return 0.0;
  state_rate_raw_ = state_rate;
  state_ = state;
  ref_ = state_ref;
  dref_ = dref;
  ddref_ = ddref;

  const double state_for_control = state;
  const double ref_for_control = ref_;
  const double state_rate_used = state_rate;

  state_used_for_control_ = state_for_control;
  ref_used_for_control_ = ref_for_control;
  state_rate_used_ = state_rate_used;

  //////////////  Actual pid computation  //////////////

  // Compute error and error rate
  error_ = state_for_control - ref_for_control;
  if (wrapToPi_)  // Wrap to [-pi, pi] if needed
    error_ = farol2_utils::wrapToPi(error_);
  error_rate_ = state_rate_used_ - dref_;
  // error_rate_ =  0.0- dref_;
  
  // Manual derivaties of everything because delta implementation
  // Keep the P increment equal to the change in wrapped proportional error.
  error_dot_ = (error_ - error_prev_) / dt;
  if (!first_it_) {
    // Compute derivative of all terms except the integral
    state_rate_dot_ = (state_rate_used - state_rate_prev_) / dt;
    state_dot_ = state_rate_used;
    error_rate_dot_ = (error_rate_ - error_rate_prev_) / dt;
    ddref_dot_ = (ddref_ - ddref_prev_) / dt;
  } else
    first_it_ = false;  // Reset first iteration flag

  // Drag feed-forward uses the selected measured or estimated state rate.
  ff_term_ = kffv_lin_ * state_rate_used_ +
             kffv_sq_ * state_rate_used_ * std::abs(state_rate_used_) + kffa_ * ddref_;
  Ka_ = 1.0 / dt;
  if (delta_implementation_) {
    // Integrate the increments of P, D and feed-forward, plus the I input.
    p_term_ = -kp_ * error_dot_ * dt;
    i_term_ = hold_integral_ ? 0.0 : -ki_ * error_ * dt;
    d_term_ = -kd_ * error_rate_dot_ * dt;
    const double ff_step = ff_term_ - ff_prev_;
    tau_d_ = (p_term_ + i_term_ + d_term_ + ff_step) / dt;
    tau_dot_ = tau_d_ - Ka_ * (tau_prev_ - tau_sat_prev_);
    tau_ = tau_prev_ + tau_dot_ * dt;
    if (hold_integral_) {
      // Saturated increments would still change the integral hidden in tau, so
      // compute the command from the held value instead.
      tau_ = held_integral_ - kp_ * error_ - kd_ * error_rate_ + ff_term_;
      tau_dot_ = (tau_ - tau_prev_) / dt;
    }
  } else {
    p_term_ = -kp_ * error_;
    d_term_ = -kd_ * error_rate_;
    // Conditional integration: block only increments that deepen saturation.
    // Recovery remains possible with asymmetric limits and at full thrust.
    const double integral_step = hold_integral_ ? 0.0 : -ki_ * error_ * dt;
    const double candidate = p_term_ + i_term_ + integral_step + d_term_ + ff_term_;
    if (!((candidate > tau_max_ && integral_step > 0.0) ||
          (candidate < tau_min_ && integral_step < 0.0))) {
      i_term_ += integral_step;
    }
    tau_ = p_term_ + i_term_ + d_term_ + ff_term_;
    tau_d_ = hold_integral_ ? 0.0 : -ki_ * error_;
    tau_dot_ = (tau_ - tau_prev_) / dt;
  }
  tau_sat_ = std::clamp(tau_, tau_min_, tau_max_);
  output_ = tau_sat_;
  ff_prev_ = ff_term_;

  // Set prev values 
  error_prev_ = error_;
  state_prev_ = state_for_control;
  state_rate_prev_ = state_rate_used;
  error_rate_prev_ = error_rate_;
  tau_prev_ = tau_;
  tau_sat_prev_ = tau_sat_;
  ddref_prev_ = ddref_;

  return tau_sat_;
}


void ControllerPID::reset() {
  first_it_ = true;
  state_ = ref_ = dref_ = ddref_ = 0.0;
  p_term_ = i_term_ = d_term_ = ff_term_ = ff_prev_ = 0.0;
  error_ = error_rate_ = error_dot_ = error_rate_dot_ = 0.0;
  state_rate_raw_ = state_rate_used_ = state_used_for_control_ = ref_used_for_control_ = 0.0;
  state_rate_dot_ = ddref_dot_ = state_dot_ = state_rate_diff_prev_ = 0.0;
  state_prev_ = state_rate_prev_ = error_prev_ = error_rate_prev_ = ddref_prev_ = 0.0;
  Ka_ = tau_d_ = tau_dot_ = tau_ = tau_prev_ = tau_sat_ = tau_sat_prev_ = output_ = 0.0;
  held_integral_ = 0.0;
}

void ControllerPID::holdIntegral(bool hold) {
  if (hold && !hold_integral_) {
    // The delta implementation has no integral of its own: it is what the last
    // command has beyond P, D and feed-forward. A saturated command hides it.
    held_integral_ = tau_prev_ != tau_sat_prev_ ? 0.0 :
      std::clamp(tau_prev_ + kp_ * error_prev_ + kd_ * error_rate_prev_ - ff_prev_, tau_min_, tau_max_);
  }
  hold_integral_ = hold;
}

void ControllerPID::setGains(double kp, double ki, double kd, double kffv_lin, double kffv_sq, double kffa) {
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
  kffv_lin_ = kffv_lin;
  kffv_sq_ = kffv_sq;
  kffa_ = kffa;
  reset();
}

}  // namespace farol_control
