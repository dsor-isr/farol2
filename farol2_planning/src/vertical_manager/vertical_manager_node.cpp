#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <farol2_inner_loop/msg/inner_loop_status.hpp>
#include <farol2_inner_loop/srv/set_modes.hpp>
#include <farol2_interfaces/msg/navigation_state.hpp>
#include <farol2_planning/msg/vertical_manager_status.hpp>
#include <farol2_planning/srv/dive_to_altitude.hpp>
#include <farol2_planning/srv/dive_to_depth.hpp>

namespace farol2_planning
{

// All callbacks run in the default mutually exclusive group. Deferred service
// replies keep the reference timer running while set_modes is outstanding.
class VerticalManagerNode : public rclcpp::Node
{
  using Clock = std::chrono::steady_clock;
  using SetModes = farol2_inner_loop::srv::SetModes;
  using Reply = std::function<void(bool, const std::string &)>;
  using Status = farol2_planning::msg::VerticalManagerStatus;
  using InnerStatus = farol2_inner_loop::msg::InnerLoopStatus;
  using Navigation = farol2_interfaces::msg::NavigationState;
  using Depth = farol2_planning::srv::DiveToDepth;
  using Altitude = farol2_planning::srv::DiveToAltitude;
  using Trigger = std_srvs::srv::Trigger;

public:
  VerticalManagerNode()
  : Node("vertical_manager")
  {
    const auto frequency = positiveParameter("node_frequency", 10.0);
    service_timeout_ = positiveParameter("service_timeout", 2.0);
    status_timeout_ = positiveParameter("status_timeout", 2.0);
    nav_timeout_ = positiveParameter("nav_timeout", 2.0);
    tolerance_ = positiveParameter("target_tolerance", 0.1);

    depth_pub_ = create_publisher<std_msgs::msg::Float32>("depth_ref", 1);
    altitude_pub_ = create_publisher<std_msgs::msg::Float32>("altitude_ref", 1);
    status_pub_ = create_publisher<Status>("vertical_status", rclcpp::QoS(1).transient_local());
    modes_ = create_client<SetModes>("inner_loop_set_modes");
    inner_sub_ = create_subscription<InnerStatus>(
      "inner_loop_status", rclcpp::QoS(1).transient_local(),
      [this](const InnerStatus & msg) {
        inner_ = msg;
        inner_received_ = Clock::now();
        if (active_ && inner_.vertical_mode == mode_) {
          confirmed_ = true;
        }
      });
    nav_sub_ = create_subscription<Navigation>("nav_state", 1,
        [this](const Navigation & msg) {nav_ = msg; nav_received_ = Clock::now();});

    depth_service_ = create_service<Depth>("dive_to_depth",
        [this](std::shared_ptr<rclcpp::Service<Depth>> service,
        std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Depth::Request> request) {
          auto reply = deferredReply<Depth>(service, header);
          if (!std::isfinite(request->depth) || request->depth < 0) {
            reply(false, "Depth must be finite and nonnegative (metres, positive down)");
            return;
          }
          select("depth", request->depth, std::move(reply));
      });
    altitude_service_ = create_service<Altitude>("dive_to_altitude",
        [this](std::shared_ptr<rclcpp::Service<Altitude>> service,
        std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Altitude::Request> request) {
          auto reply = deferredReply<Altitude>(service, header);
          if (!std::isfinite(request->altitude) || request->altitude <= 0) {
            reply(false, "Altitude must be finite and strictly positive (metres above seabed)");
            return;
          }
          select("altitude", request->altitude, std::move(reply));
      });
    surface_service_ = create_service<Trigger>("surface",
        [this](std::shared_ptr<rclcpp::Service<Trigger>> service,
        std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Trigger::Request>) {
          select(nearSurface() ? "idle" : "depth", 0.0F,
            deferredReply<Trigger>(service, header), true);
      });
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / frequency)), [this]() {tick();});
    publishStatus();
  }

private:
  struct Pending
  {
    std::string mode;
    float target;
    Reply reply;
    Clock::time_point started;
    int64_t request_id;
    uint64_t generation;
    bool surface;
  };

  static float nan() {return std::numeric_limits<float>::quiet_NaN();}

  double positiveParameter(const std::string & name, double fallback)
  {
    const auto value = declare_parameter<double>(name, fallback);
    if (!std::isfinite(value) || value <= 0) {
      throw std::invalid_argument(name + " must be finite and positive");
    }
    return value;
  }

  static bool fresh(const Clock::time_point & received, double timeout)
  {
    return received != Clock::time_point{} &&
           std::chrono::duration<double>(Clock::now() - received).count() < timeout;
  }

  bool nearSurface() const
  {
    return fresh(nav_received_, nav_timeout_) && std::isfinite(nav_.depth) &&
           nav_.depth <= tolerance_;
  }

  template<typename Service>
  static Reply deferredReply(
    std::shared_ptr<rclcpp::Service<Service>> service,
    std::shared_ptr<rmw_request_id_t> header)
  {
    return [service, header](bool success, const std::string & message) {
             typename Service::Response response;
             response.success = success;
             response.message = message;
             service->send_response(*header, response);
           };
  }

  void release(const std::string & state, const std::string & message)
  {
    active_ = confirmed_ = surfacing_ = false;
    mode_ = "idle";
    target_ = nan();
    state_ = state;
    message_ = message;
  }

  void select(const std::string & mode, float target, Reply reply, bool surface = false)
  {
    if (mode == "idle") {
      // Arrival withdraws the stream immediately, even if set_modes is down.
      if (pending_) {
        modes_->remove_pending_request(pending_->request_id);
        auto previous = std::move(pending_->reply);
        pending_.reset();
        previous(false, "Superseded by surface completion");
      }
      release("idle", "Surface reached; releasing vertical control");
    } else if (pending_) {
      reply(false, "A vertical mode request is already in progress");
      return;
    }
    if (mode != "idle" && !fresh(inner_received_, status_timeout_)) {
      reply(false, "Fresh inner-loop status unavailable");
      return;
    }
    if (!modes_->service_is_ready()) {
      message_ = "Inner-loop set_modes service unavailable";
      if (!active_) {state_ = "failed";}
      publishStatus();
      reply(false, message_);
      return;
    }

    auto request = std::make_shared<SetModes::Request>();
    request->vertical_mode = mode;  // Empty velocity/attitude preserve horizontal selections.
    const auto generation = ++generation_;
    pending_ = Pending{mode, target, std::move(reply), Clock::now(), 0, generation, surface};
    auto future = modes_->async_send_request(request,
        [this, generation](rclcpp::Client<SetModes>::SharedFuture result) {
          if (!pending_ || pending_->generation != generation) {return;}
          auto command = std::move(*pending_);
          pending_.reset();
          const auto response = result.get();
          message_ = response->message;
          if (response->success) {
            if (command.mode == "idle") {
              release("reached", "Surface reached; vertical control released");
            } else if (command.surface && nearSurface()) {
              // Navigation may have reached the surface while mode selection was pending.
              select("idle", nan(), std::move(command.reply), true);
              return;
            } else {
              mode_ = command.mode;
              target_ = command.target;
              active_ = true;
              surfacing_ = command.surface;
              confirmed_ = false;
              selected_ = Clock::now();
              state_ = "waiting";
              message_ = "Command accepted; waiting for vertical feedback";
              publishReference(); // Mode changes clear references; publish after acknowledgement.
            }
          } else if (!active_) {
            state_ = "failed";
          }
          publishStatus();
          command.reply(response->success, response->success ? message_ : response->message);
      });
    pending_->request_id = future.request_id;
    publishStatus();
  }

  void publishReference()
  {
    if (!active_) {return;}
    std_msgs::msg::Float32 reference;
    reference.data = target_;
    (mode_ == "depth" ? depth_pub_ : altitude_pub_)->publish(reference);
  }

  void tick()
  {
    if (pending_ && !fresh(pending_->started, service_timeout_)) {
      modes_->remove_pending_request(pending_->request_id);
      auto reply = std::move(pending_->reply);
      pending_.reset();
      // The remote call may have applied before its reply was lost. Withdraw
      // all references rather than resume an uncertain previous command.
      release("failed", "Inner-loop mode request timed out; references stopped; mode unconfirmed");
      reply(false, message_);
    }
    if (active_) {
      if (!fresh(inner_received_, status_timeout_)) {
        release("failed", "Inner-loop status timed out; references stopped");
      } else if (inner_.vertical_mode != mode_ &&
        (confirmed_ || !fresh(selected_, service_timeout_)))
      {
        release("failed", "Vertical mode overridden: " + inner_.vertical_reason);
      }
    }
    if (active_ && surfacing_ && nearSurface()) {
      select("idle", nan(), [](bool, const std::string &) {}, true);
    }
    publishReference();
    publishStatus();
  }

  void publishStatus()
  {
    Status status;
    status.header.stamp = now();
    status.mode = mode_;
    status.reference_active = active_;
    status.target = target_;
    status.measurement = status.error = nan();
    status.state = state_;
    status.reached = state_ == "reached";
    status.message = message_;
    if (active_) {
      status.state = "waiting";
      if (fresh(nav_received_, nav_timeout_)) {
        const auto measurement = mode_ == "depth" ? nav_.depth : nav_.altimeter;
        if (std::isfinite(measurement) && (mode_ != "altitude" || measurement > 0)) {
          status.measurement = measurement;
          status.error = target_ - measurement;
        }
      }
      if (fresh(inner_received_, status_timeout_) && confirmed_ &&
        inner_.vertical_mode == mode_ && inner_.source[2] == mode_ && inner_.active[2] &&
        std::isfinite(status.error))
      {
        status.reached = std::abs(status.error) <= tolerance_;
        status.state = status.reached ? "reached" : "tracking";
        status.message = status.reached ? "Target reached; holding reference" : "Tracking target";
      } else {
        status.message = "Waiting for valid navigation and active vertical controller";
      }
    }
    if (pending_) {
      status.state = "selecting";
      status.reached = false;
      status.message = "Waiting for inner-loop mode selection: " + pending_->mode;
    }
    status_pub_->publish(status);
  }

  double service_timeout_, status_timeout_, nav_timeout_, tolerance_;
  bool active_{false}, confirmed_{false}, surfacing_{false};
  std::string mode_{"idle"}, state_{"idle"}, message_{"No vertical command"};
  float target_{nan()};
  uint64_t generation_{0};
  Clock::time_point inner_received_{}, nav_received_{}, selected_{};
  InnerStatus inner_;
  Navigation nav_;
  std::optional<Pending> pending_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr depth_pub_, altitude_pub_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Subscription<InnerStatus>::SharedPtr inner_sub_;
  rclcpp::Subscription<Navigation>::SharedPtr nav_sub_;
  rclcpp::Client<SetModes>::SharedPtr modes_;
  rclcpp::Service<Depth>::SharedPtr depth_service_;
  rclcpp::Service<Altitude>::SharedPtr altitude_service_;
  rclcpp::Service<Trigger>::SharedPtr surface_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace farol2_planning

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<farol2_planning::VerticalManagerNode>());
  rclcpp::shutdown();
  return 0;
}
