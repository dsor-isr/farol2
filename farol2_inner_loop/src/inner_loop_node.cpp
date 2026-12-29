#include "inner_loop_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <farol2_utils/angles.hpp>

namespace {
const std::vector<std::string> velocity_modes{
  "velocity_ground_3d", "velocity_water_3d", "velocity_ground_2d",
  "velocity_water_2d", "survey_speed_ground", "open_loop"};
const std::vector<std::string> attitude_modes{"attitude", "survey_course_ground"};
const std::vector<std::string> vertical_modes{"idle", "depth", "altitude"};
const std::vector<std::string> linear{"surge", "sway", "heave"};
const std::vector<std::string> angles{"roll", "pitch", "yaw"};
const std::vector<std::string> rates{"roll_rate", "pitch_rate", "yaw_rate"};
bool contains(const std::vector<std::string> &items, const std::string &item) {
  return std::find(items.begin(), items.end(), item) != items.end();
}
bool threeDimensional(const std::string &mode) {
  return mode == "velocity_ground_3d" || mode == "velocity_water_3d";
}
}

InnerLoopNode::InnerLoopNode() : Node("inner_loop", rclcpp::NodeOptions()
    .automatically_declare_parameters_from_overrides(true)) {
  frequency_ = number("node_frequency", 10);
  timeout_ = number("ref_timeout", 2);
  nav_timeout_ = number("nav_timeout", 2);
  if (frequency_ <= 0 || timeout_ <= 0 || nav_timeout_ <= 0)
    throw std::invalid_argument("Frequency and timeouts must be positive");
  lpf_order_ = parameter<int>("lpf_order", 2);
  lpf_design_ = parameter<std::string>("lpf_design", "bessel");
  lpf_method_ = parameter<std::string>("lpf_method", "tustin");
  auto axes = parameter<std::vector<std::string>>("vehicle.linear_axes", {"surge"});
  auto angular = parameter<std::vector<std::string>>("vehicle.angular_axes", {"yaw"});
  for (const auto &axis : axes) if (!contains({"surge", "sway", "heave", "none"}, axis))
    throw std::invalid_argument("Unknown linear axis: " + axis);
  for (const auto &axis : angular) if (!contains({"roll", "pitch", "yaw", "none"}, axis))
    throw std::invalid_argument("Unknown angular axis: " + axis);
  for (size_t i = 0; i < 3; ++i) {
    supported_[i] = contains(axes, linear[i]);
    supported_[i + 3] = contains(angular, angles[i]);
  }
  velocity_modes_ = parameter<std::vector<std::string>>("available_modes.velocity",
    {"velocity_ground_3d", "velocity_water_3d", "velocity_ground_2d", "velocity_water_2d", "survey_speed_ground"});
  open_loop_max_rpm_ = parameter<std::vector<double>>("open_loop.max_rpm", {0.0});
  require_mission_active_ = parameter<bool>("open_loop.require_mission_active", false);
  if (contains(velocity_modes_, "open_loop") &&
      (open_loop_max_rpm_.empty() ||
       !std::all_of(open_loop_max_rpm_.begin(), open_loop_max_rpm_.end(),
         [](double rpm) { return std::isfinite(rpm) && rpm >= 0; }) ||
       !std::any_of(open_loop_max_rpm_.begin(), open_loop_max_rpm_.end(),
         [](double rpm) { return rpm > 0; })))
    throw std::invalid_argument("open_loop.max_rpm must define nonnegative RPM per thruster, with at least one positive entry");
  attitude_modes_ = parameter<std::vector<std::string>>("available_modes.attitude", attitude_modes);
  vertical_modes_ = parameter<std::vector<std::string>>("available_modes.vertical", {"idle"});
  for (const auto &m : velocity_modes_) if (!contains(velocity_modes, m))
    throw std::invalid_argument("Unknown velocity mode: " + m);
  for (const auto &m : attitude_modes_) if (!contains(attitude_modes, m))
    throw std::invalid_argument("Unknown attitude mode: " + m);
  for (const auto &m : vertical_modes_) if (!contains(vertical_modes, m))
    throw std::invalid_argument("Unknown vertical mode: " + m);
  if (!contains(vertical_modes_, "idle")) throw std::invalid_argument("Vertical idle must be available");
  velocity_mode_ = parameter<std::string>("startup_modes.velocity", "velocity_water_2d");
  attitude_mode_ = parameter<std::string>("startup_modes.attitude", "attitude");
  vertical_mode_ = parameter<std::string>("startup_modes.vertical", "idle");
  auto error = validateModes(velocity_mode_, attitude_mode_, vertical_mode_, true);
  if (!error.empty()) throw std::invalid_argument(error);

  for (size_t i = 0; i < 3; ++i) {
    if (supported_[i]) channels_.try_emplace(linear[i]);
    if (supported_[i + 3]) {
      channels_.try_emplace(angles[i]);
      channels_.try_emplace(rates[i]);
    }
  }
  for (const auto &name : {"depth", "altitude"})
    if (contains(vertical_modes_, name) && supported_[2]) channels_.try_emplace(name);
  for (auto &[name, channel] : channels_) {
    if (parameter<bool>(name + ".debug", false))
      channel.debug = create_publisher<farol2_inner_loop::msg::PidDebug>("debug_" + name, 1);
    reset(name);
  }
  const std::array<std::string, 6> topics{
    "thrust_x", "thrust_y", "thrust_z", "torque_x", "torque_y", "torque_z"};
  for (size_t i = 0; i < 6; ++i)
    outputs_[i] = create_publisher<std_msgs::msg::Float32>(topics[i], 1);
  rpm_ = create_publisher<farol2_interfaces::msg::ThrusterRPM>("rpm_command", 1);
  mission_ = create_subscription<std_msgs::msg::Int8>("mission_status", 1,
    [this](const std_msgs::msg::Int8 &msg) { mission_status_ = msg.data; });
  pause_ = create_subscription<std_msgs::msg::Bool>("pause_status", 1,
    [this](const std_msgs::msg::Bool &msg) { receivePause(msg.data); });
  status_ = create_publisher<farol2_inner_loop::msg::InnerLoopStatus>(
    "status", rclcpp::QoS(1).transient_local());
  navigation_ = create_subscription<farol2_interfaces::msg::NavigationState>("nav_state", 1,
    [this](const farol2_interfaces::msg::NavigationState &msg) {
      nav_ = msg; have_nav_ = true; nav_stamp_ = now();
    });
  const auto vector_subscription = [this](const std::string &topic,
                                          std::vector<std::string> names) {
    vectors_.push_back(create_subscription<geometry_msgs::msg::Vector3>(topic, 1,
      [this, names](const geometry_msgs::msg::Vector3 &msg) {
        receive(names[0], msg.x); receive(names[1], msg.y); receive(names[2], msg.z);
        if (heaveRequested(velocity_mode_)) {
          vertical_mode_ = "idle"; vertical_reason_ = "heave_override";
        }
      }));
  };
  vector_subscription("velocity_ref", linear);
  vector_subscription("attitude_ref", angles);
  vector_subscription("angular_velocity_ref", rates);
  for (const auto &name : {"depth", "altitude"})
    scalars_.push_back(create_subscription<std_msgs::msg::Float32>(std::string(name) + "_ref", 1,
      [this, name](const std_msgs::msg::Float32 &msg) { receive(name, msg.data); }));
  modes_service_ = create_service<farol2_inner_loop::srv::SetModes>("set_modes",
    std::bind(&InnerLoopNode::setModes, this, std::placeholders::_1, std::placeholders::_2));
  tuning_service_ = create_service<farol2_inner_loop::srv::ChangePidParams>("change_pid_params",
    std::bind(&InnerLoopNode::tune, this, std::placeholders::_1, std::placeholders::_2));
  last_tick_ = nav_stamp_ = now();
  timer_ = create_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / frequency_)), [this]() { tick(); });
}

double InnerLoopNode::number(const std::string &name, double fallback) {
  if (!has_parameter(name)) declare_parameter<double>(name, fallback);
  const auto p = get_parameter(name);
  const double value = p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
    ? static_cast<double>(p.as_int()) : p.as_double();
  if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite parameter: " + name);
  return value;
}

void InnerLoopNode::receive(const std::string &name, double value) {
  if (contains(angles, name) || contains(rates, name)) value = farol2_utils::deg2rad(value);
  refs_[name] = Reference{value, now(), true};
  if (!std::isfinite(value) && channels_.count(name)) reset(name);
}
std::string InnerLoopNode::referenceReason(const std::string &name) const {
  const auto it = refs_.find(name);
  if (it == refs_.end() || !it->second.received) return "missing_reference";
  if (!std::isfinite(it->second.value)) return "invalid_reference";
  const double age = (now() - it->second.stamp).seconds();
  return age < 0 || age >= timeout_ ? "reference_timeout" : "";
}
bool InnerLoopNode::fresh(const std::string &name) const { return referenceReason(name).empty(); }
bool InnerLoopNode::heaveRequested(const std::string &mode) const {
  return supported_[2] && threeDimensional(mode) && fresh("heave") && refs_.at("heave").value != 0;
}
void InnerLoopNode::reset(const std::string &name) {
  auto &c = channels_.at(name);
  const auto n = [this, &name](const std::string &key, double fallback) {
    return number(name + "." + key, fallback);
  };
  const auto b = [this, &name](const std::string &key, bool fallback) {
    return parameter<bool>(name + "." + key, fallback);
  };
  const bool wrap = contains(angles, name);
  c.pid = std::make_unique<farol_control::ControllerPID>();
  c.pid->configure(n("kp", 0), n("ki", 0), n("kd", 0), n("kffv_lin", 0),
    n("kffv_sq", 0), n("kffa", 0), n("tau_min", -1e9), n("tau_max", 1e9),
    b("delta_implementation", true), wrap, n("lpf_wc", 1));
  c.pid->holdIntegral(paused_.value_or(false));
  c.generator.configure(wrap, b("use_rate_limiter", false), n("rate_limit", 0),
    b("use_ref_lpf", b("use_lpf", true)), b("use_filtered_ref_for_control", false),
    n("lpf_wc", 1), lpf_order_, lpf_design_, lpf_method_);
}
void InnerLoopNode::receivePause(bool paused) {
  if (paused_ == paused) return;
  const bool first = !paused_.has_value();
  paused_ = paused;
  for (auto &[name, channel] : channels_) {
    // If the first report is an unpause, the vehicle was paused without saying
    // so, and what was integrated until now is windup.
    if (first && !paused) reset(name);
    else channel.pid->holdIntegral(paused);
  }
  RCLCPP_INFO(get_logger(), paused ? "Paused: holding the integral of every controller"
                                   : "Unpaused: controllers integrate again");
}
void InnerLoopNode::clear(const std::vector<std::string> &names) {
  for (const auto &name : names) {
    refs_.erase(name);
    if (channels_.count(name)) reset(name);
  }
}
std::string InnerLoopNode::validateModes(const std::string &velocity, const std::string &attitude,
                                        const std::string &vertical, bool startup) const {
  if (!contains(velocity_modes_, velocity)) return "Velocity mode unavailable";
  if (!contains(attitude_modes_, attitude)) return "Attitude mode unavailable";
  if (!contains(vertical_modes_, vertical)) return "Vertical mode unavailable";
  if (vertical != "idle" && !supported_[2]) return "Vehicle cannot control vertical force";
  if (startup && (velocity == "survey_speed_ground" || attitude == "survey_course_ground"))
    return "Survey modes cannot be startup defaults";
  if (vertical != "idle" && heaveRequested(velocity)) return "Nonzero heave reference has priority";
  return "";
}
void InnerLoopNode::setModes(const std::shared_ptr<farol2_inner_loop::srv::SetModes::Request> req,
                            std::shared_ptr<farol2_inner_loop::srv::SetModes::Response> res) {
  const auto v = req->velocity_mode.empty() ? velocity_mode_ : req->velocity_mode;
  const auto a = req->attitude_mode.empty() ? attitude_mode_ : req->attitude_mode;
  const auto z = req->vertical_mode.empty() ? vertical_mode_ : req->vertical_mode;
  res->message = validateModes(v, a, z, false);
  res->success = res->message.empty();
  if (!res->success) return;
  if (v != velocity_mode_) {
    clear(linear);
    if (velocity_mode_ == "open_loop") {
      farol2_interfaces::msg::ThrusterRPM stopped;
      stopped.header.stamp = now();
      stopped.rpm.assign(open_loop_max_rpm_.size(), 0.0);
      rpm_->publish(stopped);
    }
  }
  if (a != attitude_mode_) clear(angles);
  if (z != vertical_mode_) clear({"depth", "altitude"});
  if (!req->vertical_mode.empty()) vertical_reason_ = "service_selection";
  velocity_mode_ = v; attitude_mode_ = a; vertical_mode_ = z;
  res->message = "Modes selected; changed modes await fresh references";
}

void InnerLoopNode::tune(const std::shared_ptr<farol2_inner_loop::srv::ChangePidParams::Request> req,
                        std::shared_ptr<farol2_inner_loop::srv::ChangePidParams::Response> res) {
  if (!channels_.count(req->controller)) { res->message = "Unavailable channel"; return; }
  auto &pid = *channels_.at(req->controller).pid;
  double kp = req->kp, ki = req->ki, kd = req->kd;
  if (req->w0 > 0 && req->xi > 0 && req->mr > 0) {
    kp = req->mr * req->w0 * req->w0 * (1 + 20 * req->xi * req->xi);
    ki = req->mr * 10 * req->xi * std::pow(req->w0, 3);
    kd = req->mr * 12 * req->xi * req->w0;
  }
  const double lo = req->tau_min == 0 ? pid.tau_min_ : req->tau_min;
  const double hi = req->tau_max == 0 ? pid.tau_max_ : req->tau_max;
  if (!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd) || kp < 0 || ki < 0 || kd < 0 ||
      !std::isfinite(lo) || !std::isfinite(hi) || lo >= hi) {
    res->message = "Invalid gains or limits"; return;
  }
  const auto prefix = req->controller + ".";
  const auto result = set_parameters_atomically({rclcpp::Parameter(prefix + "kp", kp), rclcpp::Parameter(prefix + "ki", ki),
    rclcpp::Parameter(prefix + "kd", kd), rclcpp::Parameter(prefix + "tau_min", lo),
    rclcpp::Parameter(prefix + "tau_max", hi)});
  if (!result.successful) { res->message = result.reason; return; }
  reset(req->controller);
  res->success = true;
  res->message = "Gains updated; channel reset. lpf_wc remains a startup parameter.";
}

double InnerLoopNode::control(const std::string &name, double state, double rate,
                              bool measured_rate, double dt) {
  auto &c = channels_.at(name);
  const auto ref = c.generator.update(refs_.at(name).value, dt);
  const double tau = measured_rate
    ? c.pid->callController(state, ref.ref_used_for_control, rate, ref.dref, ref.ddref, dt)
    : c.pid->callController(state, ref.ref_used_for_control, ref.dref, ref.ddref, dt);
  if (c.debug) {
    farol2_inner_loop::msg::PidDebug msg;
    msg.header.stamp = now(); msg.state = state; msg.state_rate_used = c.pid->state_rate_used_;
    msg.error = c.pid->getError(); msg.error_rate = c.pid->error_rate_;
    msg.p_term = c.pid->getProportionalTerm(); msg.i_term = c.pid->getIntegralTerm();
    msg.d_term = c.pid->getDerivativeTerm(); msg.ff_term = c.pid->getFFTerm();
    msg.tau = tau; msg.tau_sat = c.pid->getTau_sat(); msg.tau_d = c.pid->getTau_d();
    msg.tau_dot = c.pid->getTauDot(); msg.a_term = c.pid->getAntiWindupTerm();
    msg.ref_raw = ref.ref_raw; msg.ref_filt = ref.ref_filt;
    msg.dref_filt = ref.dref; msg.ddref_filt = ref.ddref;
    c.debug->publish(msg);
  }
  return tau;
}

void InnerLoopNode::tick() {
  const auto stamp = now();
  const double dt = (stamp - last_tick_).seconds(); last_tick_ = stamp;
  if (heaveRequested(velocity_mode_)) {
    vertical_mode_ = "idle"; vertical_reason_ = "heave_override";
  }
  farol2_inner_loop::msg::InnerLoopStatus status;
  std::optional<farol2_interfaces::msg::ThrusterRPM> rpm_command;
  status.header.stamp = stamp; status.velocity_mode = velocity_mode_;
  status.attitude_reference_mode = attitude_mode_; status.vertical_mode = vertical_mode_;
  status.vertical_reason = vertical_reason_;
  const auto &velocity = velocity_mode_.find("water") != std::string::npos
    ? nav_.velocity_through_water : nav_.velocity_over_ground;
  std::array<double, 6> state{velocity.x, velocity.y, velocity.z,
    farol2_utils::deg2rad(double(nav_.attitude.roll)),
    farol2_utils::deg2rad(double(nav_.attitude.pitch)),
    farol2_utils::deg2rad(double(nav_.attitude.yaw))};
  std::array<double, 6> rate{0, 0, 0, farol2_utils::deg2rad(nav_.angular_velocity.x),
    farol2_utils::deg2rad(nav_.angular_velocity.y), farol2_utils::deg2rad(nav_.angular_velocity.z)};
  std::array<bool, 6> measured{false, false, false, true, true, true};
  std::array<std::string, 6> channel{linear[0], linear[1], linear[2], angles[0], angles[1], angles[2]};
  if (!threeDimensional(velocity_mode_)) channel[2].clear();
  if (velocity_mode_ == "survey_speed_ground") {
    state[0] = std::abs(nav_.speed_over_ground); channel[1].clear();
  }
  if (velocity_mode_ == "open_loop") {
    channel[0].clear(); channel[1].clear(); channel[2].clear();
    farol2_interfaces::msg::ThrusterRPM command;
    command.header.stamp = stamp;
    status.rpm_reason = referenceReason("surge");
    if (status.rpm_reason.empty() && (refs_.at("surge").value < 0 || refs_.at("surge").value > 1))
      status.rpm_reason = "rpm_fraction_out_of_range";
    if (require_mission_active_ && mission_status_ == 0) status.rpm_reason = "mission_inactive";
    if (mission_status_ == MISSION_PRE_CHECK) status.rpm_reason = "pre_check";
    status.rpm_active = status.rpm_reason.empty();
    const double fraction = status.rpm_active ? refs_.at("surge").value : 0;
    for (double max_rpm : open_loop_max_rpm_) command.rpm.push_back(fraction * max_rpm);
    if (mission_status_ != MISSION_PRE_CHECK) rpm_command = std::move(command);
    if (status.rpm_active) status.rpm_reason = "open_loop";
  }
  if (vertical_mode_ != "idle") {
    channel[2] = vertical_mode_;
    state[2] = vertical_mode_ == "depth" ? nav_.depth : nav_.altimeter;
    rate[2] = (vertical_mode_ == "depth" ? 1 : -1) * nav_.velocity_over_ground.z;
    measured[2] = true;
  }
  if (attitude_mode_ == "survey_course_ground") {
    channel[3].clear(); channel[4].clear();
    state[5] = farol2_utils::deg2rad(double(nav_.course_over_ground));
    measured[5] = false;  // Course rate is not body yaw rate.
  }
  for (size_t i = 0; i < 3; ++i) if (fresh(rates[i])) {
    channel[i + 3] = rates[i]; state[i + 3] = rate[i + 3]; measured[i + 3] = false;
  }
  const double nav_age = (stamp - nav_stamp_).seconds();
  for (size_t i = 0; i < 6; ++i) {
    auto name = channel[i];
    std::string reason;
    if (!supported_[i]) reason = "unsupported_axis";
    else if (name.empty()) reason = "idle";
    else if (!have_nav_ || nav_age < 0 || nav_age >= nav_timeout_) reason = "navigation_unavailable";
    else if (!(dt > 0 && dt <= 2 / frequency_)) reason = "invalid_dt";
    // A NaN measured rate uses the PID's state differentiator. The controlled
    // state must still be finite; infinite measured rates remain invalid.
    else if (!std::isfinite(state[i]) || (measured[i] && std::isinf(rate[i]))) reason = "invalid_feedback";
    else reason = referenceReason(name);
    if (reason.empty() && i == 0 && velocity_mode_ == "survey_speed_ground" && refs_.at(name).value < 0)
      reason = "negative_speed_magnitude";
    const bool was_active = !previous_[i].empty();
    const bool active = reason.empty();
    if (previous_[i] != (active ? name : "")) {
      if (!previous_[i].empty()) reset(previous_[i]);
      if (active) reset(name);
    }
    previous_[i] = active ? name : "";
    double output = active ? control(name, state[i], rate[i], measured[i], dt) : 0;
    if (name == "altitude") output = -output;
    if (!std::isfinite(output)) { output = 0; reason = "invalid_output"; reset(name); }
    status.source[i] = supported_[i] ? name : "";
    status.active[i] = active && reason.empty();
    status.reason[i] = reason.empty() ? (i >= 3 && contains(rates, name) ? "angular_velocity_priority" :
      (i == 2 && name == "heave" ? "velocity_owns_heave" : "tracking")) : reason;
    // Release a stopped channel once; allocation also expires commands independently.
    if (supported_[i] && (active || was_active)) { std_msgs::msg::Float32 msg; msg.data = output; outputs_[i]->publish(msg); }
  }
  bool rate_active = false, attitude_active = false;
  for (size_t i = 3; i < 6; ++i) if (status.active[i]) {
    if (contains(rates, status.source[i])) rate_active = true;
    else attitude_active = true;
  }
  status.attitude_mode = rate_active ? (attitude_active ? "mixed" : "angular_velocity")
    : (attitude_active ? attitude_mode_ : "idle");
  status_->publish(status);
  // Announce RPM ownership before publishing a direct open-loop command.
  if (rpm_command) rpm_->publish(*rpm_command);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<InnerLoopNode>());
  rclcpp::shutdown();
  return 0;
}
