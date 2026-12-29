#include "PathFollowingNode.h"
#include <farol2_utils/parameter_utils.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>

#include <farol2_utils/angles.hpp> /* Contains auxiliary functions for angle wrap */

PathFollowingNode::PathFollowingNode() : Node("path_following", 
                                              rclcpp::NodeOptions()
                                                .automatically_declare_parameters_from_overrides(true)) {
  clock_ = this->get_clock();
  if (!has_parameter("vc_timeout")) {declare_parameter<double>("vc_timeout", 1.0);}
  vc_timeout_ = get_parameter("vc_timeout").as_double();
  if (!std::isfinite(vc_timeout_) || vc_timeout_ <= 0.0) {
    throw std::invalid_argument("vc_timeout must be finite and positive");
  }
  this->initialiseSubscribers();
  this->initialisePublishers();
  /* NOTE: initialiseServices is implemented inside PathFollowingServices.cpp */
  this->initialiseServices();
  this->initialiseTimer();

  std::string default_algorithm = "breivik";
  this->get_parameter("default_algorithm", default_algorithm);

  if (!this->switchController(default_algorithm, true)) {
    RCLCPP_WARN(this->get_logger(),
      "Failed to set default_algorithm '%s'. Falling back to 'breivik'.",
      default_algorithm.c_str());
    if (!this->switchController("breivik", true)) {
      RCLCPP_ERROR(this->get_logger(), "Failed to allocate fallback controller 'breivik'.");
    }
  }
}

/**
 * @brief  Node class destructor
 */
PathFollowingNode::~PathFollowingNode() {

  /* Shutdown all the publishers and deleting the memory allocated for the PF controller */
  this->deleteCurrentController();
  
  /* Stop the timer */
  timer_->cancel();
}

/**
 * @brief  Alocates memory for Lapierre controller
 */
PathFollowing *PathFollowingNode::createControllerLapierre() {
  /* Create the publishers for the node */
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(
                                TOPIC_PUB_SURGE, 1));

  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(
                                TOPIC_PUB_YAW_RATE, 1));

  this->publishers_.push_back(create_publisher<std_msgs::msg::Float32>(
                                TOPIC_PUB_RABBIT, 1));

  /* Read the gains for the controller */
  double k1, k2, k3, theta, k_delta;
  
  k1 = get_parameter("controller_gains.lapierre.k1").as_double();
  k2 = get_parameter("controller_gains.lapierre.k2").as_double();
  k3 = get_parameter("controller_gains.lapierre.k3").as_double();
  theta = get_parameter("controller_gains.lapierre.theta").as_double();
  k_delta = get_parameter("controller_gains.lapierre.k_delta").as_double();

  /* Return the Path Following object */
  return new Lapierre(k1, k2, k3, theta, k_delta,
                      this->reference_publishers_[0], this->reference_publishers_[1], this->publishers_[0]);
}

/**
 * @brief Alocates memory for Breivik controller
 */
PathFollowing *PathFollowingNode::createControllerBreivik() {
  /* Create the publishers for the node */
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(
                                TOPIC_PUB_SURGE, 1));

  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(
                                TOPIC_PUB_YAW, 1));

  this->publishers_.push_back(create_publisher<std_msgs::msg::Float32>(
                                TOPIC_PUB_RABBIT, 1));

  /* Read the gains for the controller */
  double delta_h;

  delta_h = get_parameter("controller_gains.breivik.delta_h").as_double();
 
  /* Assign the new controller */
  return new Breivik(this->reference_publishers_[0], this->reference_publishers_[1], this->publishers_[0], delta_h);
}

PathFollowing *PathFollowingNode::createControllerAguiar() {
  /* Create the publishers for the node */
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(
                                TOPIC_PUB_SURGE, 1));

  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(
                                TOPIC_PUB_YAW_RATE, 1));

  this->publishers_.push_back(create_publisher<std_msgs::msg::Float32>(
                                TOPIC_PUB_RABBIT, 1));

  double delta, kz;
  double kk[2];
  double k_pos;
  double k_currents;

  /* Read the gains for the controller */
  delta = get_parameter("controller_gains.aguiar.delta").as_double();
  kk[0] = get_parameter("controller_gains.aguiar.kx").as_double();
  kk[1] = get_parameter("controller_gains.aguiar.ky").as_double();
  kz = get_parameter("controller_gains.aguiar.kz").as_double();
  k_pos = get_parameter("controller_gains.aguiar.k_pos").as_double();
  k_currents = get_parameter("controller_gains.aguiar.k_currents").as_double();

  /* Assign the new controller */
  return new Aguiar(delta, kk, kz, k_pos, k_currents, 
                    this->reference_publishers_[0], this->reference_publishers_[1], this->publishers_[0]);
}

PathFollowing *PathFollowingNode::createControllerRelativeHeading() {
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_SURGE, 1));
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_SWAY, 1));
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_YAW, 1));
  this->publishers_.push_back(create_publisher<std_msgs::msg::Float32>(TOPIC_PUB_RABBIT, 1));

  double kx = get_parameter("controller_gains.relative_heading.kx").as_double();
  double ky = get_parameter("controller_gains.relative_heading.ky").as_double();
  double kz = get_parameter("controller_gains.relative_heading.kz").as_double();
  double yaw_offset = get_parameter("controller_gains.relative_heading.yaw_offset").as_double();
  std::vector<double> p_sat = farol2_utils::getVectorParameter(*this, "controller_gains.relative_heading.p_sat", 2);

  return new RelativeHeading(kx, ky, kz, Eigen::Vector2d(p_sat.data()), yaw_offset,
                             this->reference_publishers_[0], this->reference_publishers_[1], this->reference_publishers_[2], this->publishers_[0]);
}

PathFollowing *PathFollowingNode::createControllerMarcelo() {
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_SURGE, 1));
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_YAW_RATE, 1));
  this->publishers_.push_back(create_publisher<std_msgs::msg::Float32>(TOPIC_PUB_RABBIT, 1));
  this->publishers_.push_back(create_publisher<std_msgs::msg::Float32>(TOPIC_PUB_OBSERVER_X, 1));
  this->publishers_.push_back(create_publisher<std_msgs::msg::Float32>(TOPIC_PUB_OBSERVER_Y, 1));

  double delta = get_parameter("controller_gains.marcelo.delta").as_double();
  double kk[2];
  kk[0] = get_parameter("controller_gains.marcelo.kx").as_double();
  kk[1] = get_parameter("controller_gains.marcelo.ky").as_double();
  double kz = get_parameter("controller_gains.marcelo.kz").as_double();
  double k_pos = get_parameter("controller_gains.marcelo.k_pos").as_double();
  double k_currents = get_parameter("controller_gains.marcelo.k_currents").as_double();
  auto rd = farol2_utils::getVector3Parameter(*this, "controller_gains.marcelo.rd");
  auto d = farol2_utils::getVector3Parameter(*this, "controller_gains.marcelo.d");

  return new Marcelo(delta, kk, kz, k_pos, k_currents, rd.data(), d.data(),
                     this->reference_publishers_[0], this->reference_publishers_[1], this->publishers_[0], this->publishers_[1], this->publishers_[2]);
}

PathFollowing *PathFollowingNode::createControllerFossen() {
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_SURGE, 1));
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_YAW, 1));

  return new Fossen(this->reference_publishers_[0], this->reference_publishers_[1], this->set_path_mode_client_);
}

PathFollowing *PathFollowingNode::createControllerRomulo() {
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_SURGE, 1));
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_SWAY, 1));
  this->publishers_.push_back(create_publisher<std_msgs::msg::Float32>(TOPIC_PUB_RABBIT, 1));

  std::vector<double> controller_gains = farol2_utils::getVectorParameter(*this, "controller_gains.romulo.ke", 4);
  double kz = get_parameter("controller_gains.romulo.kz").as_double();
  controller_gains.push_back(kz);

  return new Romulo(controller_gains, this->reference_publishers_[0], this->reference_publishers_[1], this->publishers_[0]);
}

PathFollowing *PathFollowingNode::createControllerPramod() {
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_SURGE, 1));
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_YAW, 1));
  this->publishers_.push_back(create_publisher<std_msgs::msg::Float32>(TOPIC_PUB_RABBIT, 1));

  double kp = get_parameter("controller_gains.pramod.kp").as_double();
  double ki = get_parameter("controller_gains.pramod.ki").as_double();
  std::vector<double> controller_gains{kp, ki};

  return new Pramod(controller_gains, this->reference_publishers_[0], this->reference_publishers_[1], this->publishers_[0], this->set_path_mode_client_);
}

PathFollowing *PathFollowingNode::createControllerRavi() {
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_SURGE, 1));
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_YAW, 1));
  this->publishers_.push_back(create_publisher<std_msgs::msg::Float32>(TOPIC_PUB_RABBIT, 1));

  double e_turn = get_parameter("controller_gains.ravi.e_turn").as_double();
  double min_corridor = get_parameter("controller_gains.ravi.min_corridor").as_double();
  double xi = get_parameter("controller_gains.ravi.xi").as_double();
  double w0_min = get_parameter("controller_gains.ravi.w0_min").as_double();
  double epsilon_current = get_parameter("controller_gains.ravi.epsilon_current").as_double();
  std::vector<double> controller_gains{e_turn, min_corridor, xi, w0_min, epsilon_current};

  return new Ravi(controller_gains, this->reference_publishers_[0], this->reference_publishers_[1], this->publishers_[0], this->set_path_mode_client_);
}

PathFollowing *PathFollowingNode::createControllerSamson() {
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_SURGE, 1));
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_YAW_RATE, 1));

  double k1 = get_parameter("controller_gains.samson.k1").as_double();
  double k2 = get_parameter("controller_gains.samson.k2").as_double();
  double k3 = get_parameter("controller_gains.samson.k3").as_double();
  double theta = get_parameter("controller_gains.samson.theta").as_double();
  double k_delta = get_parameter("controller_gains.samson.k_delta").as_double();

  return new Samson(k1, k2, k3, theta, k_delta, this->reference_publishers_[0], this->reference_publishers_[1], this->set_path_mode_client_);
}

PathFollowing *PathFollowingNode::createControllerIlos() {
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_SURGE, 1));
  this->reference_publishers_.push_back(create_publisher<geometry_msgs::msg::Vector3>(TOPIC_PUB_YAW, 1));
  this->publishers_.push_back(create_publisher<std_msgs::msg::Float32>(TOPIC_PUB_RABBIT, 1));

  double delta = get_parameter("controller_gains.ilos.delta").as_double();
  double ki = get_parameter("controller_gains.ilos.ki").as_double();

  return new ILOS(delta, ki, this->reference_publishers_[0], this->reference_publishers_[1], this->publishers_[0], this->set_path_mode_client_);
}

bool PathFollowingNode::switchController(const std::string &algorithm_name, bool allow_when_running) {
  if (!allow_when_running && !this->timer_->is_canceled()) {
    RCLCPP_INFO(this->get_logger(), "Can't change algorithm when PF is running.");
    return false;
  }

  std::string normalized = algorithm_name;
  std::transform(normalized.begin(), normalized.end(), normalized.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

  this->deleteCurrentController();

  try {
    if (normalized == "relative_heading") {
      this->pf_algorithm_ = this->createControllerRelativeHeading();
    } else if (normalized == "marcelo") {
      this->pf_algorithm_ = this->createControllerMarcelo();
    } else if (normalized == "aguiar") {
      this->pf_algorithm_ = this->createControllerAguiar();
    } else if (normalized == "breivik") {
      this->pf_algorithm_ = this->createControllerBreivik();
    } else if (normalized == "fossen") {
      this->pf_algorithm_ = this->createControllerFossen();
    } else if (normalized == "romulo") {
      this->pf_algorithm_ = this->createControllerRomulo();
    } else if (normalized == "lapierre") {
      this->pf_algorithm_ = this->createControllerLapierre();
    } else if (normalized == "pramod") {
      this->pf_algorithm_ = this->createControllerPramod();
    } else if (normalized == "ravi") {
      this->pf_algorithm_ = this->createControllerRavi();
    } else if (normalized == "samson") {
      this->pf_algorithm_ = this->createControllerSamson();
    } else if (normalized == "ilos") {
      this->pf_algorithm_ = this->createControllerIlos();
    } else {
      RCLCPP_WARN(this->get_logger(),
                  "Unknown default_algorithm '%s'. Valid values: relative_heading, marcelo, aguiar, breivik, fossen, romulo, lapierre, pramod, ravi, samson, ilos.",
                  algorithm_name.c_str());
      return false;
    }

    this->pf_algorithm_->setPFollowingDebugPublisher(
      create_publisher<farol2_path_following::msg::PFDebug>(TOPIC_PUB_PFOLLOWING_DEBUG, 1));
    RCLCPP_INFO(this->get_logger(), "PF controller switched to %s", normalized.c_str());
    return true;
  } catch (...) {
    RCLCPP_WARN(this->get_logger(), "Some error occured. Please reset the PF node for safety");
    this->deleteCurrentController();
    return false;
  }
}

/**
 * @brief  Deletes safely the current path following object
 */
void PathFollowingNode::deleteCurrentController() {

  /* Delete the path following object */
  if (this->pf_algorithm_) {
    delete this->pf_algorithm_;
    this->pf_algorithm_ = nullptr;
  }

  /* Empty the list of publishers */
  this->publishers_.clear();
  this->reference_publishers_.clear();
}

/**
 * @brief  Initialise all the subscribers
 */
void PathFollowingNode::initialiseSubscribers() {
  inner_loop_status_sub_ = create_subscription<farol2_inner_loop::msg::InnerLoopStatus>(
    "inner_loop_status", rclcpp::QoS(1).transient_local(),
    [this](const farol2_inner_loop::msg::InnerLoopStatus &status) {
      inner_loop_velocity_mode_ = status.velocity_mode;
      inner_loop_status_received_ = std::chrono::steady_clock::now();
    });


  this->state_sub_ = create_subscription<farol2_interfaces::msg::NavigationState>(
                      TOPIC_SUB_STATE,
                      1, std::bind(&PathFollowingNode::vehicleStateCallback, this, std::placeholders::_1));

  this->path_data_sub_ = create_subscription<farol2_planning::msg::PathData>(
                          TOPIC_SUB_PATH_DATA,
                          1, std::bind(&PathFollowingNode::pathStateCallback, this, std::placeholders::_1));

  this->vc_sub_ = create_subscription<std_msgs::msg::Float32>(
                    TOPIC_SUB_VC,
                    1, std::bind(&PathFollowingNode::vcCallback, this, std::placeholders::_1));

  this->mission_status_sub_ = create_subscription<std_msgs::msg::Int8>(
                                TOPIC_SUB_MISSION_STATUS,
                                1, std::bind(&PathFollowingNode::missionStatusCallback, this, std::placeholders::_1));

  this->pause_status_sub_ = create_subscription<std_msgs::msg::Bool>(
                              TOPIC_SUB_PAUSE_STATUS,
                              1, std::bind(&PathFollowingNode::pauseStatusCallback, this, std::placeholders::_1));
}

/**
 * @brief  Method to initialise the publishers of the path following node
 */
void PathFollowingNode::initialisePublishers() {

  this->createMissionStatusPublisher();
}

/**
 * @brief mission_status is latched (transient local) by every FAROL2 node that
 * publishes it, so a monitor that connects later still receives the current
 * status. A new publisher holds nothing until it publishes.
 */
void PathFollowingNode::createMissionStatusPublisher() {
  this->mission_status_pub_ = create_publisher<std_msgs::msg::Int8>(
                                TOPIC_PUB_MISSION_STATUS, rclcpp::QoS(1).transient_local());
  this->published_mission_status_ = -1;
}

void PathFollowingNode::publishMissionStatus(int status) {
  std_msgs::msg::Int8 msg;
  msg.data = static_cast<int8_t>(status);
  this->published_mission_status_ = status;
  this->mission_status_pub_->publish(msg);
}

/**
 * @brief  Vc callback used to update the velocity correction for cooperative
 * path following
 *
 * @param msg  A pointer to an std_msgs::msg::Float32 with the synchronization speed
 * for the virtual target gamma
 */
void PathFollowingNode::vcCallback(const std_msgs::msg::Float32 &msg) {
  if (!std::isfinite(msg.data)) {
    this->path_state_.vc = 0.0;
    vc_received_.reset();
    return;
  }
  this->path_state_.vc = msg.data;
  vc_received_ = now();
}

/**
 * @brief  Path state callback to update the path data
 *
 * @param msg  A pointer to a dsor_paths::PathData that contains information of
 * the path
 */
void PathFollowingNode::pathStateCallback(const farol2_planning::msg::PathData &msg) {

  /* If the algorithm is running, signal that we have received data from the
   * path */
  if (!this->timer_->is_canceled()) {
    has_received_path_state = true;
  }

  /* Update the gamma used to make the computations */
  this->path_state_.gamma = msg.gamma;

  /* Update the path position, derivative and second derivative */
  this->path_state_.pd << msg.pd[0], msg.pd[1], msg.pd[2];
  this->path_state_.d_pd << msg.d_pd[0], msg.d_pd[1], msg.d_pd[2];
  this->path_state_.dd_pd << msg.dd_pd[0], msg.dd_pd[1], msg.dd_pd[2];

  /* Update the angle of the tangent to the path */
  this->path_state_.psi = msg.tangent;
  this->path_state_.curvature = msg.curvature;
  this->path_state_.tangent_norm = msg.derivative_norm;

  /* The desired velocity is the combination of the path speed + coordination
   * speed */
  this->path_state_.vd = msg.vd;
  this->path_state_.d_vd = msg.d_vd;
  this->path_state_.vehicle_speed = msg.vehicle_speed;

  /* Update the bounds of the path following path parameter gamma */
  this->path_state_.gamma_min = msg.gamma_min;
  this->path_state_.gamma_max = msg.gamma_max;
}

/**
 * @brief  Vehicle state callback to update the state of the vehicle
 *
 * @param msg  A pointer to a farol2_interfaces::msg::NavigationState that contains
 * information regarding the vehicle
 */
void PathFollowingNode::vehicleStateCallback(const farol2_interfaces::msg::NavigationState &msg) {

  /* If the algorithm is running, signal that we have received data from the
   * vehicle state */
  if (!this->timer_->is_canceled()) {
    has_received_vehicle_state = true;
  }

  /* Update the vehicle position */
  this->vehicle_state_.eta1 << msg.utm_position.northing,
                               msg.utm_position.easting,
                               msg.altimeter;

  /* Update the vehicle orientation */
  double roll = farol2_utils::wrapToPi(farol2_utils::deg2rad(msg.attitude.roll));
  double pitch = farol2_utils::wrapToPi(farol2_utils::deg2rad(msg.attitude.pitch));
  double yaw = farol2_utils::wrapToPi(farol2_utils::deg2rad(msg.attitude.yaw));
  this->vehicle_state_.eta2 << roll, pitch, yaw;

  /* Update the vehicle linear velocity */
  this->vehicle_state_.v1 << msg.velocity_over_ground.x,
                             msg.velocity_over_ground.y,
                             msg.velocity_over_ground.z;

  /* Update the vehicle angular velocity */
  this->vehicle_state_.v2 << farol2_utils::deg2rad(msg.angular_velocity.x),
                             farol2_utils::deg2rad(msg.angular_velocity.y), 
                             farol2_utils::deg2rad(msg.angular_velocity.z);

  /* Update estimated current velocity in inertial frame */
  this->vehicle_state_.vc_inertial << msg.current_velocity_ned.x,
                                      msg.current_velocity_ned.y,
                                      msg.current_velocity_ned.z;
}

/**
 * @brief Initialise Timer
 */
void PathFollowingNode::initialiseTimer() {
  /* Get node frequency from parameters */
  node_frequency_ = get_parameter("node_frequency").as_double();
  
  /* Create timer */
  auto period = std::chrono::nanoseconds( static_cast<int64_t>(1e9 / node_frequency_));
  this->timer_ = create_timer(period, [this]() {timerIterCallback();});

  /* Wait for the start service to start the Path Following */
  this->timer_->cancel();
}

/**
 * @brief Method where the logic is located in order to update the control law
 */
void PathFollowingNode::timerIterCallback() {
  /* If it has not received data from the path or the vehicle, do not update the
   * algorithm */
  if (!this->has_received_path_state || !this->has_received_vehicle_state)
    return;

  // CPF may stop or crash without another callback; never retain its correction indefinitely.
  if (!vc_received_ || now() < *vc_received_ ||
    (now() - *vc_received_).seconds() > vc_timeout_)
  {
    this->path_state_.vc = 0.0;
    vc_received_.reset();
  }

  /* Update the values inside the PathFollowing controller */
  this->pf_algorithm_->UpdateVehicleState(this->vehicle_state_);
  this->pf_algorithm_->UpdatePathState(this->path_state_);
  this->pf_algorithm_->holdIntegral(this->paused_.value_or(false));

  /* Get the difference between previous update time and current update time */
  rclcpp::Time curr_time = clock_->now();  // use node's clock to match prev_time_
  rclcpp::Duration dt = curr_time - this->prev_time_;
  this->prev_time_ = curr_time;
  /* Compute the control law */
  this->pf_algorithm_->callPFController(double(dt.seconds()));

  /* Publish the results */
  this->pf_algorithm_->publish();

  /* Check if we have reached the end of the path */
  if (this->pf_algorithm_->stop()) {
    /* Ask waypoint algorithm to hold position */
    this->sendWaypoint(WP_FINISH);
    /* Reset the DR postion to the 2d state filter position */
    this->sendResetDeadReckoning();
  }
}

/**
 * @brief  Auxiliar method to send a hold position waypoint
 *
 * @param value -3 to hold the pos after the vehicle, -1 to hold position on the spot
 */
void PathFollowingNode::sendWaypoint(double value) {
  std::shared_ptr<farol2_waypoint::srv::SendWpType1::Request> req = std::make_shared<farol2_waypoint::srv::SendWpType1::Request>();
  
  req->x = value;
  req->y = value;

  wp_standard_client_->async_send_request(req);
}

/**
 * @brief  Auxiliar method to reset the DeadReckoning postion  
 * */
void PathFollowingNode::sendResetDeadReckoning() {
  std::shared_ptr<std_srvs::srv::Trigger::Request> req = std::make_shared<std_srvs::srv::Trigger::Request>();

  dr_reset_client_->async_send_request(req);
}

/**
 * @brief  Auxiliar method to stop the algorithm
 */
void PathFollowingNode::stopAlgorithm() {

  /* Inform the user that path following will stop */
  RCLCPP_INFO(get_logger(), "Path Following Node has stopped.");

  /* Stop the timer callback where the pf algorithm is invoked */
  this->timer_->cancel();

  /* Reset the Path following controller */
  this->pf_algorithm_->reset();

  /* Reset the flags used in the first iteration */
  this->has_received_vehicle_state = false;
  this->has_received_path_state = false;
  this->path_state_.vc = 0.0;
  vc_received_.reset();

  /* Call the service to reset the path */
  std::shared_ptr<farol2_planning::srv::ResetPath::Request> req = std::make_shared<farol2_planning::srv::ResetPath::Request>();
  req->reset_path = true;
  reset_path_client_->async_send_request(req);
}

/**
 * @brief  Auxiliar method to stop the algorithm
 */
void PathFollowingNode::missionStatusCallback(const std_msgs::msg::Int8 &msg) {

  /* Another node changed the status: the one this node holds latched is now
   * stale, so drop it rather than hand it to a monitor that connects later */
  if (msg.data != this->published_mission_status_ && this->published_mission_status_ != -1) {
    this->createMissionStatusPublisher();
  }

  /* If the flag changed and the path following was running, then stop */
  if (msg.data != FLAG_PF && !this->timer_->is_canceled()) {
    this->stopAlgorithm();
  }
}

/**
 * @brief  Hold the integral action while the vehicle is paused. The mission itself goes on
 */
void PathFollowingNode::pauseStatusCallback(const std_msgs::msg::Bool &msg) {
  if (this->paused_ == msg.data) return;

  /* If the first report is an unpause, the vehicle was paused without saying
   * so, and what was integrated until now is windup */
  if (!this->paused_.has_value() && !msg.data && this->pf_algorithm_ != nullptr) {
    this->pf_algorithm_->clearIntegral();
  }
  this->paused_ = msg.data;
}

/**
 * @brief Main function
 */
int main(int argc, char ** argv) {
  /* initialise ROS2 and start the node */
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathFollowingNode>());
  rclcpp::shutdown();
  return 0;
}
