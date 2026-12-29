#ifndef CONTROLLER_PID_HPP_
#define CONTROLLER_PID_HPP_

#include <string>

/**
 * @file controller_pid.hpp
 * @brief PID (Proportional-Integral-Derivative) controller with feed-forward and filtering
 * @author Ravi Regalo
 */

namespace farol_control {

class ControllerPID {
 public:
  ControllerPID() = default;

  void configure(double kp, double ki, double kd, 
                  double kffv_lin, double kffv_sq, double kffa,
                  double tau_min, double tau_max, 
                  bool delta_implementation, bool wrapToPi,
                  double state_rate_diff_wc);

  void configure(double kp, double ki, double kd, double kffv_lin, double kffv_sq, double kffa, double tau_min, double tau_max, bool delta_implementation, bool wrapToPi);
  void configure(double kp, double ki, double kd, double kffv_lin, double kffv_sq, double kffa, double tau_min, double tau_max, bool wrapToPi);
  void configure(double kp, double ki, double kd, double tau_min, double tau_max, bool delta_implementation, bool wrapToPi);
  void configure(double kp, double ki, double kd, double tau_min, double tau_max, bool wrapToPi);

  double callController(double state, double state_ref, double dref, double ddref, double dt);

  // Prefer a finite measured state_rate; NaN selects the filtered state derivative.
  double callController(double state, double state_ref, double state_rate,
        double dref, double ddref, double dt);

  void setGains(double kp, double ki, double kd, double kffv_lin, double kffv_sq, double kffa);

  void reset();

  /**
   * @brief Hold the integral at its current value, for example while the vehicle is paused.
   * P, D and feed-forward stay active. Holding survives reset().
   */
  void holdIntegral(bool hold);

  double getError() { return error_; }
  double getIntegralTerm() { return i_term_; }
  double getProportionalTerm() { return p_term_; }
  double getDerivativeTerm() { return d_term_; }
  double getFFTerm() { return ff_term_; }
  double getTau_d() { return tau_d_; }
  double getTau_sat() { return tau_sat_; }
  double getAntiWindupTerm() { return Ka_ * (tau_prev_ - tau_sat_prev_); }
  double getTauDot() { return tau_dot_; }
  double getTau() { return tau_; }
  double getOutput() { return output_; }

  double state_{0.0};
  double ref_{0.0};
  double dref_{0.0};
  double ddref_{0.0};
  double kffv_lin_{0.0};
  double kffv_sq_{0.0};
  double kffa_{0.0};
  double p_term_{0.0};
  double i_term_{0.0};
  double d_term_{0.0};
  double ff_term_{0.0};
  double error_dot_{0.0};
  double error_rate_dot_{0.0};
  double state_rate_raw_ = 0.0;
  double state_rate_used_ = 0.0;
  double state_used_for_control_ = 0.0;
  double ref_used_for_control_ = 0.0;

  double kp_{0.0};
  double ki_{0.0};
  double kd_{0.0};
  double tau_min_{0.0};
  double tau_max_{0.0};
  bool wrapToPi_{false};
  bool configured_ = false;
  bool delta_implementation_ = true;
  double state_rate_diff_wc_ = 1.0;

  double error_ = 0.0;
  double error_rate_ = 0.0;
  double tau_d_ = 0.0;

  bool first_it_ = true;
  double state_rate_dot_ = 0.0;
  double ddref_dot_ = 0.0;
  double state_dot_ = 0.0;
  double state_prev_ = 0.0;
  double state_rate_diff_prev_ = 0.0;
  double error_prev_ = 0.0;
  double error_rate_prev_ = 0.0;
  double state_rate_prev_ = 0.0;
  double ddref_prev_ = 0.0;

  double Ka_ = 0.0;
  double tau_dot_ = 0.0;
  double tau_ = 0.0;
  double tau_prev_ = 0.0;
  double tau_sat_ = 0.0;
  double tau_sat_prev_ = 0.0;
  double output_ = 0.0;
  double ff_prev_ = 0.0;
  bool hold_integral_ = false;
  double held_integral_ = 0.0;  // Delta implementation only.

 private:
  double callControllerImpl(double state, double state_ref, double state_rate,
                            double dref, double ddref, double dt);
  double differentiateState(double state, double dt);
};

}  // namespace farol_control

#endif  // CONTROLLER_PID_HPP_
