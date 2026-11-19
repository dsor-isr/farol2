#include "inner_loop_node.hpp"

#include <array>
#include <cmath>
#include <limits>

namespace {
const char *referenceTopicForController(const std::string &name) {
  if (name == "surge") return TOPIC_SUB_SURGE_REF;
  if (name == "sway") return TOPIC_SUB_SWAY_REF;
  if (name == "heave") return TOPIC_SUB_HEAVE_REF;
  if (name == "depth") return TOPIC_SUB_DEPTH_REF;
  if (name == "altitude") return TOPIC_SUB_ALTITUDE_REF;
  if (name == "yaw") return TOPIC_SUB_YAW_REF;
  if (name == "pitch") return TOPIC_SUB_PITCH_REF;
  if (name == "roll") return TOPIC_SUB_ROLL_REF;
  if (name == "yaw_rate") return TOPIC_SUB_YAW_RATE_REF;
  if (name == "pitch_rate") return TOPIC_SUB_PITCH_RATE_REF;
  if (name == "roll_rate") return TOPIC_SUB_ROLL_RATE_REF;
  return nullptr;
}

const char *debugTopicForController(const std::string &name) {
  if (name == "surge") return TOPIC_PUB_DEBUG_SURGE;
  if (name == "sway") return TOPIC_PUB_DEBUG_SWAY;
  if (name == "heave") return TOPIC_PUB_DEBUG_HEAVE;
  if (name == "depth") return TOPIC_PUB_DEBUG_DEPTH;
  if (name == "altitude") return TOPIC_PUB_DEBUG_ALTITUDE;
  if (name == "yaw") return TOPIC_PUB_DEBUG_YAW;
  if (name == "pitch") return TOPIC_PUB_DEBUG_PITCH;
  if (name == "roll") return TOPIC_PUB_DEBUG_ROLL;
  if (name == "yaw_rate") return TOPIC_PUB_DEBUG_YAW_RATE;
  if (name == "pitch_rate") return TOPIC_PUB_DEBUG_PITCH_RATE;
  if (name == "roll_rate") return TOPIC_PUB_DEBUG_ROLL_RATE;
  return nullptr;
}
}  // namespace

/* Constructor */
InnerLoopNode::InnerLoopNode() : Node("inner_loop_node", 
                  rclcpp::NodeOptions()
                    .allow_undeclared_parameters(false)
                    .automatically_declare_parameters_from_overrides(true)) {

  clock_ = this->get_clock();
  last_update_time_ = clock_->now();

  auto now = clock_->now();

  controller_last_reference_ = {
    {"surge", now},
    {"sway", now},
    {"heave", now},
    {"depth", now},
    {"altitude", now},
    {"yaw", now},
    {"pitch", now},
    {"roll", now},
    {"yaw_rate", now},
    {"pitch_rate", now},
    {"roll_rate", now}
  };

  controller_has_reference_ = {
    {"surge", false},
    {"sway", false},
    {"heave", false},
    {"depth", false},
    {"altitude", false},
    {"yaw", false},
    {"pitch", false},
    {"roll", false},
    {"yaw_rate", false},
    {"pitch_rate", false},
    {"roll_rate", false}
  };
  
  /* Initialise body wrench request forces and torques as 0 */
  resetBodyWrenchRequest();
  
  loadParams();

  initialiseSubscribers();
  initialisePublishers();
  initialiseServices();
  
  createControllers();

  // Build the dispatch table after controllers are instantiated.
  initializeControllerConfigs();
  initialiseTimers();

}

/* Destructor */
InnerLoopNode::~InnerLoopNode() {
  /* Stop the timer */
  timer_->cancel();
}

/**
 * @brief Load parameters
 */
void InnerLoopNode::loadParams() {
  std::map<std::string, rclcpp::Parameter> raw_controllers_configuration;

  configured_controllers_.clear();
  controller_names_.clear();
  controller_parameters_.clear();
  controller_debug_.clear();

  const bool has_controller_list = this->get_parameter("controllers", configured_controllers_) &&
                                   !configured_controllers_.empty();

  // Optional allow-list: if absent, all known channels are considered and
  // later filtered by each channel's `enabled` flag.
  if (has_controller_list) {
    for (const auto &name : configured_controllers_) {
      if (controller_map_.count(name) == 0) {
        RCLCPP_WARN(get_logger(), "Ignoring unknown controller '%s' listed in parameter 'controllers'.", name.c_str());
        continue;
      }
      controller_names_.insert(name);
    }
  } else {
    for (const auto &[name, _] : controller_map_) {
      controller_names_.insert(name);
    }
  }

  /* Get raw flatten list of configured controllers */
  /* Example of the map's keys: */
  /* - node_frequency */
  /* - pitch.enabled */
  /* - pitch.kd */
  /* - pitch.ki */
  /* - pitch.kp */
  /* - topics.publishers.body_wrench_request */
  /* - topics.subscribers.nav_state */
  if (!get_node_parameters_interface()->get_parameters_by_prefix(
        "", raw_controllers_configuration)) {
    /* If no controller configurations were found */
    RCLCPP_ERROR(get_logger(), "No controllers found in control config file.");
    rclcpp::shutdown();
  }

  /* Populate data structure with parameters for each controller */
  for (const auto & [key, param] : raw_controllers_configuration) {
    /* Get string from key up to first ".", which is potentially a controller name */
    const std::string name = key.substr(0, key.find('.'));

    /* If key corresponds to a parameter from a controller */
    if (controller_names_.find(name) != controller_names_.end()) {
      /* If no parameter has been added yet for controller in name string */
      if (controller_parameters_.find(name) == controller_parameters_.end()) {
        /* Create entry for controller in key string */
        controller_parameters_.insert({name, {}});
      }
      
      /* Get name of the parameter */
      const std::string param_name = key.substr(name.length() + 1, -1);

      /* Add parameter for this controller. */
      /* Here it is assumed that the parameters for each controller are always */
      /* double (except for the "enabled" parameter) otherwise the parameter is skipped */
      try {
        if (param_name == "enabled") {
          controller_parameters_[name].insert({param_name, param.as_bool() ? 1.0 : 0.0});
          RCLCPP_DEBUG(get_logger(), "BOOL %s: %d", key.c_str(), param.as_bool());
        } else if (param_name == "debug") {
          controller_debug_[name] = param.as_bool();
          RCLCPP_DEBUG(get_logger(), "BOOL %s: %d", key.c_str(), param.as_bool());
        } else if (param_name == "use_ref_lpf") {
          controller_parameters_[name].insert({param_name, param.as_bool() ? 1.0 : 0.0});
          RCLCPP_DEBUG(get_logger(), "BOOL %s: %d", key.c_str(), param.as_bool());
        } else if (param_name == "use_lpf") {
          // Backward compatibility for legacy configs.
          controller_parameters_[name].insert({"use_ref_lpf", param.as_bool() ? 1.0 : 0.0});
          RCLCPP_DEBUG(get_logger(), "BOOL %s: %d", key.c_str(), param.as_bool());
        } else if (param_name == "delta_implementation") {
          controller_parameters_[name].insert({param_name, param.as_bool() ? 1.0 : 0.0});
          RCLCPP_DEBUG(get_logger(), "BOOL %s: %d", key.c_str(), param.as_bool());
        } else if (param_name == "use_state_lpf") {
          controller_parameters_[name].insert({param_name, param.as_bool() ? 1.0 : 0.0});
          RCLCPP_DEBUG(get_logger(), "BOOL %s: %d", key.c_str(), param.as_bool());
        } else if (param_name == "use_state_lpf_for_state_rate") {
          controller_parameters_[name].insert({param_name, param.as_bool() ? 1.0 : 0.0});
          RCLCPP_DEBUG(get_logger(), "BOOL %s: %d", key.c_str(), param.as_bool());
        } else if (param_name == "use_filtered_state_for_control") {
          controller_parameters_[name].insert({param_name, param.as_bool() ? 1.0 : 0.0});
          RCLCPP_DEBUG(get_logger(), "BOOL %s: %d", key.c_str(), param.as_bool());
        } else if (param_name == "use_filtered_ref_for_control") {
          controller_parameters_[name].insert({param_name, param.as_bool() ? 1.0 : 0.0});
          RCLCPP_DEBUG(get_logger(), "BOOL %s: %d", key.c_str(), param.as_bool());
        } else if (param_name == "use_rate_limiter") {
          controller_parameters_[name].insert({param_name, param.as_bool() ? 1.0 : 0.0});
          RCLCPP_DEBUG(get_logger(), "BOOL %s: %d", key.c_str(), param.as_bool());
        } else {
          controller_parameters_[name].insert({param_name, (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
            ? static_cast<double>(param.as_int()) : param.as_double())});
          RCLCPP_DEBUG(get_logger(), "DOUBLE %s: %f", key.c_str(), controller_parameters_[name].at(param_name));
        }

      } catch(...) {
        RCLCPP_INFO(get_logger(), "Unexpected parameter (not boolean or double) found for controller %s: %s", name.c_str(), param_name.c_str());
        continue;
      }
    }
  }

  std::set<std::string> enabled_controllers;
  for (const auto &name : controller_names_) {
    const auto controller_it = controller_parameters_.find(name);
    if (controller_it == controller_parameters_.end()) {
      continue;
    }

    const auto enabled_it = controller_it->second.find("enabled");
    if (enabled_it != controller_it->second.end() && enabled_it->second != 0.0) {
      enabled_controllers.insert(name);
    }
  }
  // Keep only channels explicitly enabled in configuration.
  controller_names_ = enabled_controllers;

  if (controller_names_.empty()) {
    RCLCPP_WARN(get_logger(), "No enabled controllers found. Node will run without applying control effort.");
  }

  node_frequency_ = this->get_parameter("node_frequency").as_double();
  if (!this->has_parameter("ref_timeout")) {
    this->declare_parameter<double>("ref_timeout", 2.0);
  }
  ref_timeout_ = this->get_parameter("ref_timeout").as_double();
  if (ref_timeout_ <= 0.0) {
    RCLCPP_WARN(get_logger(), "Invalid ref_timeout (%f). Falling back to 2.0 seconds.", ref_timeout_);
    ref_timeout_ = 2.0;
  }

  if (!has_parameter("linear_velocity_source")) {
    declare_parameter<std::string>("linear_velocity_source", "water");
  }
  linear_velocity_source_ = get_parameter("linear_velocity_source").as_string();
  if (linear_velocity_source_ != "water" && linear_velocity_source_ != "ground") {
    throw std::invalid_argument("linear_velocity_source must be 'water' or 'ground'");
  }
  if (!std::isfinite(node_frequency_) || node_frequency_ <= 0.0) {
    throw std::invalid_argument("node_frequency must be finite and positive");
  }
  course_instead_of_yaw_ = this->get_parameter("course_instead_of_yaw").as_bool();
  lpf_order_ = this->get_parameter("lpf_order").as_int();
  lpf_method_ = this->get_parameter("lpf_method").as_string();
  lpf_design_ = this->get_parameter("lpf_design").as_string();
}

/**
 * @brief Initialise Subscribers
 */
void InnerLoopNode::initialiseSubscribers() {
  nav_state_sub_ = create_subscription<farol2_interfaces::msg::NavigationState>(
                    TOPIC_SUB_NAV_STATE,
                    1, std::bind(&InnerLoopNode::navStateCallback, this, std::placeholders::_1));

  for (const auto &name : controller_names_) {
    if (controller_map_.count(name) == 0) {
      continue;
    }

    const char *topic = referenceTopicForController(name);
    if (topic == nullptr) {
      RCLCPP_WARN(get_logger(), "Missing reference topic mapping for controller '%s'.", name.c_str());
      continue;
    }
    reference_subscribers_[name] = create_subscription<std_msgs::msg::Float32>(
      topic,
      1,
      [this, name](const std_msgs::msg::Float32 &msg) {
        this->referenceCallback(name, msg.data);
      });
  }
}

/**
 * @brief Initialise Publishers
 */
void InnerLoopNode::initialisePublishers() {
  thrust_x_pub_ = create_publisher<std_msgs::msg::Float32>(
                    TOPIC_PUB_THRUST_X, 1);

  thrust_y_pub_ = create_publisher<std_msgs::msg::Float32>(
                    TOPIC_PUB_THRUST_Y, 1);

  thrust_z_pub_ = create_publisher<std_msgs::msg::Float32>(
                    TOPIC_PUB_THRUST_Z, 1);

  torque_x_pub_ = create_publisher<std_msgs::msg::Float32>(
                    TOPIC_PUB_TORQUE_X, 1);

  torque_y_pub_ = create_publisher<std_msgs::msg::Float32>(
                    TOPIC_PUB_TORQUE_Y, 1);

  torque_z_pub_ = create_publisher<std_msgs::msg::Float32>(
                    TOPIC_PUB_TORQUE_Z, 1);
  /*
  body_wrench_request_pub_ = create_publisher<farol2_allocation::msg::BodyWrenchRequest>(
                    "body_wrench_request", 1);
  
  */
  for (const auto& [name, dbg] : controller_debug_) {
    if (!dbg) continue;
    const char *topic = debugTopicForController(name);
    if (topic == nullptr) {
      RCLCPP_WARN(get_logger(), "Missing debug topic mapping for controller '%s'.", name.c_str());
      continue;
    }
    debug_publishers_[name] = create_publisher<farol2_inner_loop::msg::PidDebug>(topic, 1);
  }          
}

/**
 * @brief Initialise Services
 */
void InnerLoopNode::initialiseServices() {
  /* Service servers */
  /* Service to change controllers' parameters */
  change_params_srv_ = create_service<farol2_inner_loop::srv::ChangeParams>(
                        SERVICE_CHANGE_PARAMS,
                        std::bind(&InnerLoopNode::changeParamsCallback, this, std::placeholders::_1, std::placeholders::_2));

  /* Service to set course control flag */
  course_instead_of_yaw_srv_ = create_service<std_srvs::srv::SetBool>(
                        SERVICE_COURSE_CONTROL,
                        std::bind(&InnerLoopNode::courseControlCallback, this, std::placeholders::_1, std::placeholders::_2));

  /* service clients */
  /*... */

  return;
}

/**
 * @brief Initialise Timers
 */
void InnerLoopNode::initialiseTimers() {
  /* Create timer */
  timer_ = create_timer
    (std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / node_frequency_)),
    std::bind(&InnerLoopNode::timerCallback, this));
}

const geometry_msgs::msg::Vector3 &InnerLoopNode::linearVelocity() const {
  return linear_velocity_source_ == "ground" ? nav_state_.velocity_over_ground
                                            : nav_state_.velocity_through_water;
}

void InnerLoopNode::navStateCallback(const farol2_interfaces::msg::NavigationState &msg) {
  nav_state_ = msg;
  has_nav_state_ = true;
}

void InnerLoopNode::referenceCallback(const std::string &controller_name, double raw_value) {
  if (!std::isfinite(raw_value)) return;
  double ref_value = raw_value;

  // Linear channels use incoming values directly; angular channels keep
  // internal references in radians.
  if (controller_name == "surge") surge_ref_ = ref_value;
  else if (controller_name == "sway") sway_ref_ = ref_value;
  else if (controller_name == "heave") heave_ref_ = ref_value;
  else if (controller_name == "depth") depth_ref_ = ref_value;
  else if (controller_name == "altitude") altitude_ref_ = ref_value;
  else if (controller_name == "yaw") {
    ref_value = farol2_utils::deg2rad(raw_value);
    yaw_ref_ = ref_value;
  } else if (controller_name == "pitch") {
    ref_value = farol2_utils::deg2rad(raw_value);
    pitch_ref_ = ref_value;
  } else if (controller_name == "roll") {
    ref_value = farol2_utils::deg2rad(raw_value);
    roll_ref_ = ref_value;
  } else if (controller_name == "yaw_rate") {
    ref_value = farol2_utils::deg2rad(raw_value);
    yaw_rate_ref_ = ref_value;
  } else if (controller_name == "pitch_rate") {
    ref_value = farol2_utils::deg2rad(raw_value);
    pitch_rate_ref_ = ref_value;
  } else if (controller_name == "roll_rate") {
    ref_value = farol2_utils::deg2rad(raw_value);
    roll_rate_ref_ = ref_value;
  }

  const auto now = clock_->now();
  controller_has_reference_[controller_name] = true;
  controller_last_reference_[controller_name] = now;
}

void InnerLoopNode::createControllers() {
  const auto get_controller_param = [this](const std::string &name,
                                           const std::string &param,
                                           double default_value) {
    const auto controller_it = controller_parameters_.find(name);
    if (controller_it == controller_parameters_.end()) {
      return default_value;
    }

    const auto param_it = controller_it->second.find(param);
    return param_it != controller_it->second.end() ? param_it->second : default_value;
  };

  struct ControllerInitSpec {
    const char *name;
    bool wrap_to_pi;
  };

  // All channels now share the same PID implementation, so creation can be
  // table-driven with per-channel metadata kept in one place.
  const std::array<ControllerInitSpec, 11> controller_specs{{
    {"surge", false},
    {"sway", false},
    {"heave", false},
    {"depth", false},
    {"altitude", false},
    {"yaw", true},
    {"pitch", true},
    {"roll", true},
    {"yaw_rate", false},
    {"pitch_rate", false},
    {"roll_rate", false},
  }};

  const auto create_pid = [this, &get_controller_param](const std::string &name,
                                                        std::unique_ptr<ControllerPID> &controller,
                                                        double kffv_lin,
                                                        double kffv_sq,
                                                        double kffa,
                                                        bool wrap_to_pi) {
    const bool use_ref_lpf = get_controller_param(name, "use_ref_lpf", 1.0) != 0.0;
    const bool delta_implementation = get_controller_param(name, "delta_implementation", 1.0) != 0.0;
    const bool use_filtered_ref_for_control = get_controller_param(name, "use_filtered_ref_for_control", 0.0) != 0.0;
    const bool use_rate_limiter = get_controller_param(name, "use_rate_limiter", 0.0) != 0.0;
    const double rate_limit = get_controller_param(name, "rate_limit", 0.0);
    const double lpf_wc = get_controller_param(name, "lpf_wc", 1.0);

    reference_generators_[name] = std::make_unique<farol_control::ReferenceGenerator>();
    reference_generators_[name]->configure(wrap_to_pi,
                                           use_rate_limiter,
                                           rate_limit,
                                           use_ref_lpf,
                                           use_filtered_ref_for_control,
                                           lpf_wc,
                                           lpf_order_,
                                           lpf_design_,
                                           lpf_method_);
    reference_outputs_[name] = reference_generators_[name]->output();

    controller = std::make_unique<ControllerPID>();
    controller->configure(get_controller_param(name, "kp", 0.0),
                          get_controller_param(name, "ki", 0.0),
                          get_controller_param(name, "kd", 0.0),
                          kffv_lin,
                          kffv_sq,
                          kffa,
                          get_controller_param(name, "tau_min", -std::numeric_limits<double>::max()),
                          get_controller_param(name, "tau_max", std::numeric_limits<double>::max()),
                          delta_implementation,
                          wrap_to_pi,
                          lpf_wc);
  };

  for (const auto &spec : controller_specs) {
    if (!controller_names_.count(spec.name)) {
      continue;
    }

    // Feed-forward gains are optional for every channel.
    create_pid(spec.name,
               controllers_[spec.name],
               get_controller_param(spec.name, "kffv_lin", 0.0),
               get_controller_param(spec.name, "kffv_sq", 0.0),
               get_controller_param(spec.name, "kffa", 0.0),
               spec.wrap_to_pi);
  }
}

void InnerLoopNode::initializeControllerConfigs() {
  controller_configs_.clear();

  const auto make_pid_config = [this](const std::string &name,
                                      const std::function<double()> &get_state,
                                      const std::function<double()> &get_ref,
                                      const std::function<double()> &get_rate,
                                      const std::function<void(double)> &accumulate_output) {
    return ControllerConfig{name, controllers_.at(name).get(), true,
                            get_state, get_ref, get_rate, accumulate_output};
  };
  const auto make_pid_no_rate_config = [&make_pid_config](const std::string &name,
                                      const std::function<double()> &get_state,
                                      const std::function<double()> &get_ref,
                                      const std::function<void(double)> &accumulate_output) {
    auto config = make_pid_config(name, get_state, get_ref,
                                 []() { return 0.0; }, accumulate_output);
    config.has_state_rate = false;
    return config;
  };

  for (const auto &name : controller_names_) {
    if (controller_map_.count(name) == 0) {
      continue;
    }

    // Each case binds state/ref/rate accessors and output axis mapping for the
    // generic controller execution path.
    switch (controller_map_[name]) {
      case SURGE:
        controller_configs_[name] = make_pid_no_rate_config(
          name,
          [this]() { return linearVelocity().x; },
          [this]() { return surge_ref_; },
          [this](double tau) { body_wrench_request_msg_.wrench.force.x += tau; });
        break;

      case SWAY:
        controller_configs_[name] = make_pid_no_rate_config(
          name,
          [this]() { return linearVelocity().y; },
          [this]() { return sway_ref_; },
          [this](double tau) { body_wrench_request_msg_.wrench.force.y += tau; });
        break;

      case HEAVE:
        controller_configs_[name] = make_pid_no_rate_config(
          name,
          [this]() { return linearVelocity().z; },
          [this]() { return heave_ref_; },
          [this](double tau) { body_wrench_request_msg_.wrench.force.z += tau; });
        break;

      case DEPTH:
        controller_configs_[name] = make_pid_config(
          name,
          [this]() { return static_cast<double>(nav_state_.depth); },
          [this]() { return depth_ref_; },
          [this]() { return nav_state_.velocity_over_ground.z; },
          [this](double tau) { body_wrench_request_msg_.wrench.force.z += tau; });
        break;

      case ALTITUDE:
        controller_configs_[name] = make_pid_config(
          name,
          [this]() { return static_cast<double>(nav_state_.altimeter); },
          [this]() { return altitude_ref_; },
          [this]() { return -nav_state_.velocity_over_ground.z; },
          [this](double tau) { body_wrench_request_msg_.wrench.force.z -= tau; });
        break;

      case YAW:
        controller_configs_[name] = make_pid_config(
          name,
          [this]() -> double {
            if (course_instead_of_yaw_) {
              return farol2_utils::deg2rad(static_cast<double>(nav_state_.course_over_ground));
            }
            return farol2_utils::deg2rad(static_cast<double>(nav_state_.attitude.yaw));
          },
          [this]() { return yaw_ref_; },
          [this]() -> double {
            return farol2_utils::deg2rad(static_cast<double>(nav_state_.angular_velocity.z));
          },
          [this](double tau) { body_wrench_request_msg_.wrench.torque.z += tau; });
        break;

      case PITCH:
        controller_configs_[name] = make_pid_config(
          name,
          [this]() { return farol2_utils::deg2rad(nav_state_.attitude.pitch); },
          [this]() { return pitch_ref_; },
          [this]() { return farol2_utils::deg2rad(nav_state_.angular_velocity.y); },
          [this](double tau) { body_wrench_request_msg_.wrench.torque.y += tau; });
        break;

      case ROLL:
        controller_configs_[name] = make_pid_config(
          name,
          [this]() { return farol2_utils::deg2rad(nav_state_.attitude.roll); },
          [this]() { return roll_ref_; },
          [this]() { return farol2_utils::deg2rad(nav_state_.angular_velocity.x); },
          [this](double tau) { body_wrench_request_msg_.wrench.torque.x += tau; });
        break;

      case YAW_RATE:
        controller_configs_[name] = make_pid_no_rate_config(
          name,
          [this]() { return farol2_utils::deg2rad(nav_state_.angular_velocity.z); },
          [this]() { return yaw_rate_ref_; },
          [this](double tau) { body_wrench_request_msg_.wrench.torque.z += tau; });
        break;

      case PITCH_RATE:
        controller_configs_[name] = make_pid_no_rate_config(
          name,
          [this]() { return farol2_utils::deg2rad(nav_state_.angular_velocity.y); },
          [this]() { return pitch_rate_ref_; },
          [this](double tau) { body_wrench_request_msg_.wrench.torque.y += tau; });
        break;

      case ROLL_RATE:
        controller_configs_[name] = make_pid_no_rate_config(
          name,
          [this]() { return farol2_utils::deg2rad(nav_state_.angular_velocity.x); },
          [this]() { return roll_rate_ref_; },
          [this](double tau) { body_wrench_request_msg_.wrench.torque.x += tau; });
        break;
    }
  }
}


/**
 * @brief Timer callback for this node.
 *        Where the algorithms will constantly run.
 */
void InnerLoopNode::timerCallback() {

  auto now = clock_->now();

  double dt = (now - last_update_time_).seconds();
  //RCLCPP_INFO(get_logger(), "dt: %f", dt);

  last_update_time_ = now;

  // Safety guard: skip cycles with invalid or excessively delayed dt.
  if (dt <= 0.0 || dt > 2.0/node_frequency_) { //Check if the dt is correct or if the timer had a big delay
    RCLCPP_WARN(get_logger(), "PID Timer callback - dt value abnormal (%f). Skipping this iteration.", dt);
    return;
  }


  /* Run controllers to update body wrench request */
  callControllers(dt);

  /* Go through existing controllers */
  /* Don't publish if controller hasn't received references */
  static std::set<std::string>::iterator it;
  for (it = controller_names_.begin(); it != controller_names_.end(); it++) {
    /* If controller is not enabled or hasn't received a reference, skip it publishing */
    if (!has_nav_state_ || !controller_parameters_[*it]["enabled"] || !controller_has_reference_[*it] || !hasRecentReference(controller_last_reference_[*it])) {
      continue;
    }

    /* If controller is enabled */
    /* Publish individual forces and torques messages */
    switch (controller_map_[*it]){
      case SURGE:
        float32_msg_.data = body_wrench_request_msg_.wrench.force.x;
        thrust_x_pub_->publish(float32_msg_);
        break;
      case SWAY:
        float32_msg_.data = body_wrench_request_msg_.wrench.force.y;
        thrust_y_pub_->publish(float32_msg_);
        break;
      case HEAVE:
        float32_msg_.data = body_wrench_request_msg_.wrench.force.z;
        thrust_z_pub_->publish(float32_msg_);
        break;
      case DEPTH:
        float32_msg_.data = body_wrench_request_msg_.wrench.force.z;
        thrust_z_pub_->publish(float32_msg_);
        break;
      case ALTITUDE:
        float32_msg_.data = body_wrench_request_msg_.wrench.force.z;
        thrust_z_pub_->publish(float32_msg_);
        break;
      case YAW:
        float32_msg_.data = body_wrench_request_msg_.wrench.torque.z;
        torque_z_pub_->publish(float32_msg_);
        break;
      case PITCH:
        float32_msg_.data = body_wrench_request_msg_.wrench.torque.y;
        torque_y_pub_->publish(float32_msg_);
        break;
      case ROLL:
        float32_msg_.data = body_wrench_request_msg_.wrench.torque.x;
        torque_x_pub_->publish(float32_msg_);
        break;
      case YAW_RATE:
        float32_msg_.data = body_wrench_request_msg_.wrench.torque.z;
        torque_z_pub_->publish(float32_msg_);
        break;
      case PITCH_RATE:
        float32_msg_.data = body_wrench_request_msg_.wrench.torque.y;
        torque_y_pub_->publish(float32_msg_);
        break;
      case ROLL_RATE:
        float32_msg_.data = body_wrench_request_msg_.wrench.torque.x;
        torque_x_pub_->publish(float32_msg_);
        break;
    }
  }

  /* Set body wrench request to 0 */
  resetBodyWrenchRequest();

  return;
}

/**
 * @brief Change controllers' parameters callback.
 */
void InnerLoopNode::changeParamsCallback(const std::shared_ptr<farol2_inner_loop::srv::ChangeParams::Request> request,
                               std::shared_ptr<farol2_inner_loop::srv::ChangeParams::Response> response) {
  const auto it = controller_configs_.find(request->controller);
  if (it == controller_configs_.end()) {
    response->success = false;
    response->message = "Controller is not enabled: " + request->controller;
    return;
  }
  auto &pid = *it->second.controller;
  double kp = request->kp, ki = request->ki, kd = request->kd;
  if (request->w0 > 0 && request->xi > 0 && request->mr > 0) {
    kp = request->mr * request->w0 * request->w0 * (1 + 20 * request->xi * request->xi);
    ki = request->mr * 10 * request->xi * std::pow(request->w0, 3);
    kd = request->mr * 12 * request->xi * request->w0;
  }
  // A zero limit means "leave unchanged", preserving gain-only requests.
  const double lower = request->tau_min != 0.0 ? request->tau_min : pid.tau_min_;
  const double upper = request->tau_max != 0.0 ? request->tau_max : pid.tau_max_;
  if (!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd) ||
      kp < 0 || ki < 0 || kd < 0 || !std::isfinite(lower) ||
      !std::isfinite(upper) || lower >= upper) {
    response->success = false;
    response->message = "Gains must be finite and nonnegative; limits must be finite and ordered.";
    return;
  }
  pid.tau_min_ = lower;
  pid.tau_max_ = upper;
  pid.setGains(kp, ki, kd, pid.kffv_lin_, pid.kffv_sq_, pid.kffa_);
  response->success = true;
  response->message = "Updated " + request->controller + " controller; PID state reset.";
  if (request->lpf_wc != 0.0) {
    response->message += " lpf_wc ignored: configure the reference generator at startup.";
  }
}

void InnerLoopNode::courseControlCallback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                                std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
  course_instead_of_yaw_ = request->data;
  response->success = true;
  response->message = "Course control flag set to: " + std::string(request->data ? "true" : "false");
}

bool InnerLoopNode::hasRecentReference(const rclcpp::Time &last_reference_timestamp) {
  const int32_t secs = static_cast<int32_t>(std::floor(ref_timeout_));
  const uint32_t nanosecs = static_cast<uint32_t>((ref_timeout_ - std::floor(ref_timeout_))*1e9);
  
  RCLCPP_DEBUG(get_logger(), "Now: %ld, Last: %ld, Duration: %ld.", clock_->now().nanoseconds(), last_reference_timestamp.nanoseconds(), rclcpp::Duration(secs, nanosecs).nanoseconds());

  if (clock_->now() - last_reference_timestamp < rclcpp::Duration(secs, nanosecs)) {
    return true;
  }

  return false;
}

void InnerLoopNode::callControllers(double dt) {
  for (const auto &name : controller_names_) {
    if (!has_nav_state_ || !controller_parameters_[name]["enabled"] || !controller_has_reference_[name]) {
      continue;
    }

    auto it = controller_configs_.find(name);
    if (it != controller_configs_.end()) {
      auto rg_it = reference_generators_.find(name);
      if (rg_it != reference_generators_.end() && rg_it->second) {
        if (!hasRecentReference(controller_last_reference_[name])) {
          it->second.controller->reset();
          const double state = it->second.get_state();
          rg_it->second->reset(state);
          reference_outputs_[name] = rg_it->second->update(state, dt);
          continue;
        }

        // Use control-loop dt to make reference derivatives deterministic and less noisy.
        reference_outputs_[name] = rg_it->second->update(it->second.get_ref(), dt);
      }
      executeController(it->second, dt);
    }
  }

  return;
}

void InnerLoopNode::executeController(const ControllerConfig &cfg, double dt) {
  const auto ref_it = reference_outputs_.find(cfg.name);
  const bool has_ref_out = (ref_it != reference_outputs_.end());
  const double ref_used = has_ref_out ? ref_it->second.ref_used_for_control : cfg.get_ref();
  const double dref = has_ref_out ? ref_it->second.dref : 0.0;
  const double ddref = has_ref_out ? ref_it->second.ddref : 0.0;

  auto &pid = *cfg.controller;
  tau_ = cfg.has_state_rate
    ? pid.callController(cfg.get_state(), ref_used, cfg.get_rate(), dref, ddref, dt)
    : pid.callController(cfg.get_state(), ref_used, dref, ddref, dt);

  farol2_inner_loop::msg::PidDebug debug_msg;
  debug_msg.header.stamp = clock_->now();
  debug_msg.error = pid.getError();
  debug_msg.error_rate = pid.error_rate_;
  debug_msg.error_rate_dot = pid.error_rate_dot_;
  debug_msg.p_term = pid.getProportionalTerm();
  debug_msg.i_term = pid.getIntegralTerm();
  debug_msg.d_term = pid.getDerivativeTerm();
  debug_msg.ff_term = pid.getFFTerm();
  debug_msg.tau_d = pid.getTau_d();
  debug_msg.tau_dot = pid.getTauDot();
  debug_msg.tau_sat = pid.getTau_sat();
  debug_msg.a_term = pid.getAntiWindupTerm();
  debug_msg.tau = pid.getOutput();
  debug_msg.state = pid.state_;
  debug_msg.state_rate_used = pid.state_rate_used_;
  debug_msg.ref_raw = has_ref_out ? ref_it->second.ref_raw : ref_used;
  debug_msg.ref_filt = has_ref_out ? ref_it->second.ref_filt : ref_used;
  if (pid.wrapToPi_) {
    debug_msg.ref_raw = farol2_utils::wrapTo2Pi(debug_msg.ref_raw);
    debug_msg.ref_filt = farol2_utils::wrapTo2Pi(debug_msg.ref_filt);
  }
  debug_msg.dref_filt = dref;
  debug_msg.ddref_filt = ddref;

  // Keep debug publication behavior per controller as configured.
  if (controller_debug_[cfg.name]) {
    auto it = debug_publishers_.find(cfg.name);
    if (it != debug_publishers_.end()) {
      it->second->publish(debug_msg);
    }
  }

  // Accumulate this channel output into the correct wrench axis.
  cfg.accumulate_output(tau_);
}

void InnerLoopNode::resetBodyWrenchRequest() {
  /* Set body wrench request to 0 */
  body_wrench_request_msg_.wrench.force.x = 0.0;
  body_wrench_request_msg_.wrench.force.y = 0.0;
  body_wrench_request_msg_.wrench.force.z = 0.0;
  body_wrench_request_msg_.wrench.torque.x = 0.0;
  body_wrench_request_msg_.wrench.torque.y = 0.0;
  body_wrench_request_msg_.wrench.torque.z = 0.0;
}

/**
 * @brief Main function
 */
int main(int argc, char ** argv) {
  /* initialise ROS2 and start the node */
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<InnerLoopNode>());
  rclcpp::shutdown();
  return 0;
}
