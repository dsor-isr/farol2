#include <geometry_msgs/msg/vector3.hpp>
#pragma once
#include "PathFollowing.h"

/**
 * @brief Path following using an improved versionof Pramod's algorithm for path following
 *  I put my name but i dont want to remove credits to the original authors of the 
 *  algorithm, as well as Luis Sebastião who helped with the brainstorming.
 *    Controls:
 *      - yaw
 *      - surge
 *    Supports Cooperative Path Following - False (i think)
 *    Contains Currents Observers - True (uses the one built into the nav filter)
 *
 * @author    Ravi Regalo
 * @version   1.0a
 * @date      2021
 * @copyright MIT
 */
class Ravi : public PathFollowing {

  public:

    /**
     * @brief Constructor method for the Path Following class
     *
    * @param gains A vector with the gains of the controller
    * (5 gains: e_turn, min_corridor, xi, w0_min, epsilon_current)
     * @param surge_pub The ROS surge publisher
     * @param yaw_pub The ROS yaw publisher
     * @param mode_client The ROS service client to change the mode of operation of the path (to the closest point)
     */
    Ravi(std::vector<double> gains,
         rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr surge_pub,
         rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr yaw_pub,
         rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr gamma_pub,
         rclcpp::Client<farol2_planning::srv::SetMode>::SharedPtr mode_client);

    /**
     * @brief  Method that given an array of doubles, updates the gains of the controller
     *
    * @param gains A vector of gains of the controller
    * (5 gains: e_turn, min_corridor, xi, w0_min, epsilon_current)
     *
     * @return a boolean which represents the success of the operation
     */
    bool setPFGains(std::vector<double> gains) override;

    /**
     * @brief  Method that implements the path following control law
     *
     * @param dt The time diference between the previous and current call (in seconds)
     */
    void callPFController(double dt) override;

    /**
     * @brief  Method to publish the data from the path following
     */
    void publish_private() override;

    /**
     * @brief  Method used to start the algorithm in the first run
     */
    void start() override;

    /**
     * @brief  Method used to check whether we reached the end of the algorithm or not
     *
     * @return The success of the operation
     */
    bool stop() override;

    /**
     * @brief  Method used to reset the algorithm control parameters
     * when running the algorithm more than once
     *
     * @return  Whether the reset was made successfully or not
     */
    bool reset() override;

    /** @brief Drop the accumulated cross-track integral */
    void clearIntegral() override {sigma_ = 0.0;}


  private:

    /**
     * @brief Controller paramter gains
     */
    double e_turn_;
    double min_corridor_;
    double xi_;
    double w0_min_;
    double epsilon_current_;

    /**
     * @brief Variables to store the desired references
     */
    double desired_surge_{0.0};
    double desired_yaw_{0.0};
    double sigma_{0.0};
    bool first_ = true;
    double vc_hat_ = 0.0;

    /**
     * @brief ROS publishers
     */
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr surge_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr yaw_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr gamma_pub_;

    /**
     * @brief ROS service to use the closest point to the path
     */
    rclcpp::Client<farol2_planning::srv::SetMode>::SharedPtr mode_client_;

};
