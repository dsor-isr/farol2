#pragma once

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int8.hpp>
#include <farol2_interfaces/msg/thruster_rpm.hpp>
#include <farol2_interfaces/msg/navigation_state.hpp>
#include <farol2_inner_loop/msg/inner_loop_status.hpp>
#include <farol2_inner_loop/msg/pid_debug.hpp>
#include <farol2_inner_loop/srv/set_modes.hpp>
#include <farol2_inner_loop/srv/change_pid_params.hpp>
#include <farol2_inner_loop/controller_pid.hpp>
#include <farol2_inner_loop/reference_generator.hpp>

/// mission_status while an operator drives each actuator directly: allocation then owns the RPM.
static constexpr int MISSION_PRE_CHECK = 9;

class InnerLoopNode : public rclcpp::Node {
 public:
  InnerLoopNode();
 private:
  struct Reference {
    double value{0};
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    bool received{false};
  };
  struct Channel {
    std::unique_ptr<farol_control::ControllerPID> pid;
    farol_control::ReferenceGenerator generator;
    rclcpp::Publisher<farol2_inner_loop::msg::PidDebug>::SharedPtr debug;
  };
  template<class T> T parameter(const std::string &name, T fallback) {
    if (!has_parameter(name)) declare_parameter<T>(name, fallback);
    return get_parameter(name).get_value<T>();
  }
  double number(const std::string &name, double fallback);
  void receive(const std::string &name, double value);
  std::string referenceReason(const std::string &name) const;
  bool fresh(const std::string &name) const;
  bool heaveRequested(const std::string &mode) const;
  void reset(const std::string &name);
  void clear(const std::vector<std::string> &names);
  std::string validateModes(const std::string &velocity, const std::string &attitude,
                            const std::string &vertical, bool startup) const;
  void setModes(const std::shared_ptr<farol2_inner_loop::srv::SetModes::Request> request,
                std::shared_ptr<farol2_inner_loop::srv::SetModes::Response> response);
  void tune(const std::shared_ptr<farol2_inner_loop::srv::ChangePidParams::Request> request,
            std::shared_ptr<farol2_inner_loop::srv::ChangePidParams::Response> response);
  void receivePause(bool paused);
  void tick();
  double control(const std::string &channel, double state, double rate,
                 bool measured_rate, double dt);

  std::map<std::string, Reference> refs_;
  std::map<std::string, Channel> channels_;
  std::array<std::string, 6> previous_{};
  std::array<bool, 6> supported_{};
  std::vector<std::string> velocity_modes_, attitude_modes_, vertical_modes_;
  std::string velocity_mode_, attitude_mode_, vertical_mode_;
  std::string vertical_reason_{"startup_selection"};
  double frequency_, timeout_, nav_timeout_;
  std::vector<double> open_loop_max_rpm_;
  bool require_mission_active_{false};
  int mission_status_{0};
  rclcpp::Publisher<farol2_interfaces::msg::ThrusterRPM>::SharedPtr rpm_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr mission_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pause_;
  std::optional<bool> paused_;  // Empty (not paused) until a driver reports it.
  int lpf_order_;
  std::string lpf_design_, lpf_method_;
  rclcpp::Time last_tick_, nav_stamp_;
  bool have_nav_{false};
  farol2_interfaces::msg::NavigationState nav_;
  std::array<rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr, 6> outputs_;
  rclcpp::Publisher<farol2_inner_loop::msg::InnerLoopStatus>::SharedPtr status_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr> vectors_;
  std::vector<rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr> scalars_;
  rclcpp::Subscription<farol2_interfaces::msg::NavigationState>::SharedPtr navigation_;
  rclcpp::Service<farol2_inner_loop::srv::SetModes>::SharedPtr modes_service_;
  rclcpp::Service<farol2_inner_loop::srv::ChangePidParams>::SharedPtr tuning_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};
