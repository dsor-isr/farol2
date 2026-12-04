#include <geometry_msgs/msg/vector3.hpp>
#pragma once
#include <wp_controller.h>

/**
 * @brief  Waypoint controller using surge and yaw, where the nose of
 * the vehicle points to the desired position
 */
class WpStandard : public WaypointController {
private:
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr surge_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr yaw_pub_;
  bool open_loop_;

  void calculateRef(Vehicle_t state, WPref_t wp_ref, bool turn_radius_flag) override;

  void publish() override;

public:
  WpStandard(rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr surge_pub,
             rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr yaw_pub,
             bool open_loop);
  virtual ~WpStandard() {}
};
