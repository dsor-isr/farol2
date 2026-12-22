#include "farol2_cpf/cpf_control.hpp"
#include "farol2_cpf/msg/cpf_gamma.hpp"
#include "farol2_cpf/srv/change_topology.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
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

class CpfNode : public rclcpp::Node
{
  using Gamma = msg::CpfGamma;
  using Trigger = std_srvs::srv::Trigger;
  using Topology = srv::ChangeTopology;

public:
  CpfNode() : Node("cpf")
  {
    const auto id = parameter<int64_t>("vehicle_id", 0);
    if (id < 0 || id > std::numeric_limits<uint32_t>::max()) {
      throw std::invalid_argument("vehicle_id must fit an unsigned 32-bit integer");
    }
    const double frequency = parameter<double>("node_frequency", 10.0);
    if (!std::isfinite(frequency) || frequency <= 0.0 || frequency > 1000.0) {
      throw std::invalid_argument("node_frequency must be in (0, 1000] Hz");
    }
    // Topology and gains are live parameters; all other controller settings are startup-only.
    const auto matrix = declare_parameter<std::vector<int64_t>>("adjacency_matrix",
      {0, 1, 1, 1, 0, 1, 1, 1, 0});
    EventTriggeredConfig config;
    config.k_epsilon = parameter<double>("gains.event_triggered.k_epsilon", 0.01, false);
    config.c0 = parameter<double>("gains.event_triggered.c0", 0.001, false);
    config.c1 = parameter<double>("gains.event_triggered.c1", 0.01, false);
    config.alpha = parameter<double>("gains.event_triggered.alpha", 1.0, false);
    config.local_timeout = parameter<double>("local_timeout", 1.0);
    config.peer_timeout = parameter<double>("peer_timeout", 3.0);
    config.max_broadcast_interval = parameter<double>("max_broadcast_interval", 1.0);
    if (config.max_broadcast_interval + 1.0 / frequency >= config.peer_timeout) {
      throw std::invalid_argument("peer_timeout must exceed broadcast interval plus one timer period");
    }
    controller_ = std::make_unique<EventTriggered>(matrix, static_cast<uint32_t>(id), config);

    correction_pub_ = create_publisher<std_msgs::msg::Float32>("vc", 1);
    const auto network_qos = rclcpp::QoS(10).reliable().durability_volatile();
    gamma_pub_ = create_publisher<Gamma>("network_gamma", network_qos);
    gamma_sub_ = create_subscription<Gamma>("network_gamma", network_qos,
      [this](const Gamma & message) {
        const auto time = currentTime();
        if (!enabled_ || message.vehicle_id == controller_->vehicleId()) {return;}
        if (message.active) {
          controller_->update(time, message.vehicle_id, message.gamma, message.vd);
        } else {
          controller_->deactivate(message.vehicle_id);
        }
      });
    path_sub_ = create_subscription<farol2_planning::msg::PathData>("path_data", 1,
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
    start_service_ = create_service<Trigger>("start",
      [this](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
        if (!enabled_) {
          controller_->reset();
          last_time_.reset();
          enabled_ = true;
        }
        response->success = true;
        response->message = "CPF enabled; waiting for fresh path data";
      });
    stop_service_ = create_service<Trigger>("stop",
      [this](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
        stop();
        response->success = true;
        response->message = "CPF stopped; correction cleared";
      });
    parameters_callback_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        try {
          // Validate the entire batch without modifying the running controller.
          prepareUpdate(parameters);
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
        const auto update = prepareUpdate(parameters);
        if (update.topology) {controller_->changeTopology(*update.topology);}
        controller_->updateGains(update.gains);
      });
    topology_service_ = create_service<Topology>("change_topology",
      [this](std::shared_ptr<Topology::Request> request,
      std::shared_ptr<Topology::Response> response) {
        const auto result = set_parameters_atomically({
          rclcpp::Parameter("adjacency_matrix", request->adjacency_matrix)});
        response->success = result.successful;
        response->message = result.successful ? "Topology updated" : result.reason;
      });
    timer_ = create_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / frequency)), [this]() {tick();});
    RCLCPP_INFO(get_logger(), "CPF vehicle %u in a %zu-vehicle topology; initially stopped",
      controller_->vehicleId(), controller_->networkSize());
  }

private:
  struct ControllerUpdate
  {
    EventTriggeredGains gains;
    std::optional<std::vector<int64_t>> topology;
  };

  ControllerUpdate prepareUpdate(const std::vector<rclcpp::Parameter> & parameters) const
  {
    ControllerUpdate update{controller_->gains(), std::nullopt};
    for (const auto & value : parameters) {
      const auto & name = value.get_name();
      if (name == "adjacency_matrix") {
        update.topology = value.as_integer_array();
        controller_->validateTopologyChange(*update.topology);
      } else if (name == "gains.event_triggered.k_epsilon") {
        update.gains.k_epsilon = value.as_double();
      } else if (name == "gains.event_triggered.c0") {
        update.gains.c0 = value.as_double();
      } else if (name == "gains.event_triggered.c1") {
        update.gains.c1 = value.as_double();
      } else if (name == "gains.event_triggered.alpha") {
        update.gains.alpha = value.as_double();
      } else {
        throw std::invalid_argument("Only adjacency_matrix and event-triggered gains can change at runtime");
      }
    }
    EventTriggered::validateGains(update.gains);
    return update;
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
    if (last_time_ && time < *last_time_) {
      publishGamma(false);
      controller_->reset();
      publishCorrection(0.0);
    }
    last_time_ = time;
    return time;
  }

  void publishGamma(bool active)
  {
    Gamma message;
    message.header.stamp = now();
    message.vehicle_id = controller_->vehicleId();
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
    publishGamma(false);
    controller_->reset();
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

  std::unique_ptr<EventTriggered> controller_;
  bool enabled_{false};
  bool advertised_active_{false};
  std::optional<double> last_time_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr correction_pub_;
  rclcpp::Publisher<Gamma>::SharedPtr gamma_pub_;
  rclcpp::Subscription<Gamma>::SharedPtr gamma_sub_;
  rclcpp::Subscription<farol2_planning::msg::PathData>::SharedPtr path_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr mission_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_service_, stop_service_;
  rclcpp::Service<Topology>::SharedPtr topology_service_;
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
