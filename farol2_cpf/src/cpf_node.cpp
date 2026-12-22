#include "farol2_cpf/cpf_control.hpp"
#include "farol2_cpf/msg/cpf_fleet.hpp"
#include "farol2_cpf/msg/cpf_gamma.hpp"
#include "farol2_cpf/srv/set_fleet.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <farol2_planning/msg/path_data.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace farol2_cpf
{

// One vehicle's CPF participant, /<vehicle>/cpf. It starts in no fleet; SetFleet
// (from Polar, or any client) puts it in one: it then exchanges progress on
// /cpf/<fleet>/gamma with the fleet's other members, in the given topology.
class CpfNode : public rclcpp::Node
{
  using Gamma = msg::CpfGamma;
  using Fleet = msg::CpfFleet;
  using SetFleet = srv::SetFleet;
  using Trigger = std_srvs::srv::Trigger;

public:
  CpfNode() : Node("cpf")
  {
    // The vehicle is the node's namespace: /myellow0/cpf belongs to myellow0.
    vehicle_ = std::string(get_namespace()).substr(1);
    if (vehicle_.empty()) {
      throw std::invalid_argument("run cpf in its vehicle's namespace, e.g. /myellow0");
    }
    const double frequency = parameter<double>("node_frequency", 10.0);
    if (!std::isfinite(frequency) || frequency <= 0.0 || frequency > 1000.0) {
      throw std::invalid_argument("node_frequency must be in (0, 1000] Hz");
    }
    // Gains are live parameters; all other controller settings are startup-only.
    config_.k_epsilon = parameter<double>("gains.event_triggered.k_epsilon", 0.01, false);
    config_.c0 = parameter<double>("gains.event_triggered.c0", 0.001, false);
    config_.c1 = parameter<double>("gains.event_triggered.c1", 0.01, false);
    config_.alpha = parameter<double>("gains.event_triggered.alpha", 1.0, false);
    config_.local_timeout = parameter<double>("local_timeout", 1.0);
    config_.peer_timeout = parameter<double>("peer_timeout", 3.0);
    config_.max_broadcast_interval = parameter<double>("max_broadcast_interval", 1.0);
    EventTriggered::validateConfig(config_);
    if (config_.max_broadcast_interval + 1.0 / frequency >= config_.peer_timeout) {
      throw std::invalid_argument("peer_timeout must exceed broadcast interval plus one timer period");
    }

    correction_pub_ = create_publisher<std_msgs::msg::Float32>("path_following/vc", 1);
    fleet_pub_ = create_publisher<Fleet>("~/fleet", rclcpp::QoS(1).reliable().transient_local());
    path_sub_ = create_subscription<farol2_planning::msg::PathData>("path_following/path_data", 1,
      [this](const farol2_planning::msg::PathData & message) {
        const auto time = currentTime();
        if (enabled_) {
          controller_->update(time, controller_->vehicleId(), message.gamma, message.vd);
        }
      });
    mission_sub_ = create_subscription<std_msgs::msg::Int8>("mission_status", 1,
      [this](const std_msgs::msg::Int8 & message) {
        // PF uses mission code 6. A mission switch withdraws this participant.
        if (message.data != 6 && enabled_) {stop();}
      });
    start_service_ = create_service<Trigger>("~/Start",
      [this](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
        if (!controller_) {
          response->success = false;
          response->message = "not in a fleet: assign one with SetFleet first";
          return;
        }
        if (!enabled_) {
          controller_->reset();
          last_time_.reset();
          enabled_ = true;
        }
        response->success = true;
        response->message = "CPF enabled in fleet " + fleet_ + "; waiting for fresh path data";
      });
    stop_service_ = create_service<Trigger>("~/Stop",
      [this](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
        stop();
        response->success = true;
        response->message = "CPF stopped; correction cleared";
      });
    fleet_service_ = create_service<SetFleet>("~/SetFleet",
      [this](std::shared_ptr<SetFleet::Request> request,
      std::shared_ptr<SetFleet::Response> response) {
        try {
          response->message = setFleet(*request);
          response->success = true;
        } catch (const std::exception & error) {
          response->success = false;
          response->message = error.what();
        }
      });
    parameters_callback_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        try {
          // Validate the entire batch without modifying the running controller.
          prepareGains(parameters);
        } catch (const std::exception & error) {
          result.successful = false;
          result.reason = error.what();
        }
        return result;
      });
    parameters_applied_callback_ = add_post_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters) {
        // This runs only after every validator and the parameter store accepted the batch.
        // Callbacks share the default mutually exclusive group with the control timer.
        const auto gains = prepareGains(parameters);
        static_cast<EventTriggeredGains &>(config_) = gains;
        if (controller_) {controller_->updateGains(gains);}
      });
    timer_ = create_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / frequency)), [this]() {tick();});
    publishFleet();
    RCLCPP_INFO(get_logger(), "CPF for %s: in no fleet until SetFleet; initially stopped",
      vehicle_.c_str());
  }

private:
  // Applies a SetFleet request, or throws without changing anything.
  std::string setFleet(const SetFleet::Request & request)
  {
    if (request.fleet.empty()) {
      if (enabled_) {throw std::runtime_error("CPF is running: stop it before leaving the fleet");}
      if (fleet_.empty()) {return "not in a fleet";}
      const auto left = fleet_;
      gamma_sub_.reset();
      gamma_pub_.reset();
      controller_.reset();
      fleet_.clear();
      members_.clear();
      matrix_.clear();
      publishFleet();
      RCLCPP_INFO(get_logger(), "Left fleet %s", left.c_str());
      return "left fleet " + left;
    }

    // A fleet name becomes a topic name token: /cpf/<fleet>/gamma.
    static const std::regex fleet_name("[A-Za-z][A-Za-z0-9_]*");
    if (!std::regex_match(request.fleet, fleet_name)) {
      throw std::invalid_argument("fleet name must start with a letter and use only letters, "
              "digits and _: " + request.fleet);
    }
    const auto & members = request.members;
    if (members.size() < 2) {throw std::invalid_argument("a fleet needs at least two members");}
    if (std::set<std::string>(members.begin(), members.end()).size() != members.size()) {
      throw std::invalid_argument("fleet members must be unique");
    }
    const auto self = std::find(members.begin(), members.end(), vehicle_);
    if (self == members.end()) {
      throw std::invalid_argument("members do not include this vehicle, " + vehicle_);
    }
    const auto size = members.size();
    auto matrix = request.adjacency_matrix;
    if (matrix.empty()) {
      matrix.assign(size * size, 1);
      for (std::size_t i = 0; i < size; ++i) {matrix[i * size + i] = 0;}
    }
    if (matrix.size() != size * size) {
      throw std::invalid_argument("adjacency_matrix must be " + std::to_string(size) + "x" +
              std::to_string(size) + ", one row and column per member");
    }

    // Same fleet and members: only the topology changes, which is allowed while CPF runs.
    if (request.fleet == fleet_ && members == members_) {
      controller_->changeTopology(matrix);
      matrix_ = matrix;
      publishFleet();
      return "topology of fleet " + fleet_ + " updated";
    }
    if (enabled_) {throw std::runtime_error("CPF is running: stop it before changing the fleet");}
    // Build first: a bad topology leaves the current fleet untouched.
    auto controller = std::make_unique<EventTriggered>(
      matrix, static_cast<uint32_t>(self - members.begin()), config_);
    if (request.fleet != fleet_) {
      // A new fleet is a new topic: drop the old one first.
      gamma_sub_.reset();
      gamma_pub_.reset();
      const auto topic = "/cpf/" + request.fleet + "/gamma";
      const auto network_qos = rclcpp::QoS(10).reliable().durability_volatile();
      gamma_pub_ = create_publisher<Gamma>(topic, network_qos);
      gamma_sub_ = create_subscription<Gamma>(topic, network_qos,
        [this](const Gamma & message) {receiveGamma(message);});
    }
    controller_ = std::move(controller);
    fleet_ = request.fleet;
    members_ = members;
    matrix_ = matrix;
    advertised_active_ = false;
    publishFleet();
    RCLCPP_INFO(get_logger(), "In fleet %s as member %zu of %zu", fleet_.c_str(),
      static_cast<std::size_t>(controller_->vehicleId()) + 1, size);
    return "in fleet " + fleet_ + " as member " +
           std::to_string(controller_->vehicleId() + 1) + " of " + std::to_string(size);
  }

  void receiveGamma(const Gamma & message)
  {
    const auto time = currentTime();
    if (!enabled_ || message.vehicle == vehicle_) {return;}
    const auto member = std::find(members_.begin(), members_.end(), message.vehicle);
    if (member == members_.end()) {return;}
    const auto id = static_cast<uint32_t>(member - members_.begin());
    if (message.active) {
      controller_->update(time, id, message.gamma, message.vd);
    } else {
      controller_->deactivate(id);
    }
  }

  EventTriggeredGains prepareGains(const std::vector<rclcpp::Parameter> & parameters) const
  {
    EventTriggeredGains gains = config_;
    for (const auto & value : parameters) {
      const auto & name = value.get_name();
      if (name == "gains.event_triggered.k_epsilon") {
        gains.k_epsilon = value.as_double();
      } else if (name == "gains.event_triggered.c0") {
        gains.c0 = value.as_double();
      } else if (name == "gains.event_triggered.c1") {
        gains.c1 = value.as_double();
      } else if (name == "gains.event_triggered.alpha") {
        gains.alpha = value.as_double();
      } else {
        throw std::invalid_argument("Only the event-triggered gains can change at runtime");
      }
    }
    EventTriggered::validateGains(gains);
    return gains;
  }

  template<typename T>
  T parameter(const std::string & name, const T & fallback, bool read_only = true)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = read_only;
    return declare_parameter<T>(name, fallback, descriptor);
  }

  double currentTime()
  {
    const double time = now().seconds();
    if (last_time_ && time < *last_time_ && controller_) {
      publishGamma(false);
      controller_->reset();
      publishCorrection(0.0);
    }
    last_time_ = time;
    return time;
  }

  void publishFleet()
  {
    Fleet message;
    message.fleet = fleet_;
    message.members = members_;
    message.adjacency_matrix = matrix_;
    fleet_pub_->publish(message);
  }

  void publishGamma(bool active)
  {
    if (!gamma_pub_) {return;}
    Gamma message;
    message.header.stamp = now();
    message.vehicle = vehicle_;
    message.gamma = controller_->gamma();
    message.vd = controller_->speed();
    message.active = active;
    gamma_pub_->publish(message);
    advertised_active_ = active;
  }

  void publishCorrection(double value)
  {
    std_msgs::msg::Float32 message;
    message.data = static_cast<float>(value);
    correction_pub_->publish(message);
  }

  void stop()
  {
    enabled_ = false;
    if (controller_) {
      publishGamma(false);
      controller_->reset();
    }
    publishCorrection(0.0);
  }

  void tick()
  {
    const auto time = currentTime();
    if (!enabled_) {publishCorrection(0.0); return;}
    if (!controller_->localFresh(time)) {
      if (advertised_active_) {
        publishGamma(false);
        controller_->reset();
      }
      publishCorrection(0.0);
      return;
    }
    publishCorrection(controller_->correction(time));
    if (controller_->shouldBroadcast(time)) {publishGamma(true);}
  }

  std::string vehicle_;
  EventTriggeredConfig config_;
  // The fleet: empty when in none. controller_ exists exactly while in a fleet;
  // enabled_ (CPF running) implies it.
  std::string fleet_;
  std::vector<std::string> members_;
  std::vector<int64_t> matrix_;
  std::unique_ptr<EventTriggered> controller_;
  bool enabled_{false};
  bool advertised_active_{false};
  std::optional<double> last_time_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr correction_pub_;
  rclcpp::Publisher<Fleet>::SharedPtr fleet_pub_;
  rclcpp::Publisher<Gamma>::SharedPtr gamma_pub_;
  rclcpp::Subscription<Gamma>::SharedPtr gamma_sub_;
  rclcpp::Subscription<farol2_planning::msg::PathData>::SharedPtr path_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr mission_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_service_, stop_service_;
  rclcpp::Service<SetFleet>::SharedPtr fleet_service_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_callback_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr parameters_applied_callback_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace farol2_cpf

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<farol2_cpf::CpfNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("cpf"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
