#include <geometry_msgs/msg/vector3.hpp>
#pragma once

#include <chrono>
#include <optional>
#include <math.h>
#include <stdlib.h>
#include <string>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"

/* Include the messages used by publishers */
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int8.hpp"

/* Messages used to receive data from the vehicle and from the path */
#include "farol2_interfaces/msg/navigation_state.hpp"
#include "farol2_inner_loop/msg/inner_loop_status.hpp"
#include "farol2_inner_loop/srv/set_modes.hpp"
#include "farol2_planning/msg/path_data.hpp"
#include "farol2_path_following/msg/pf_debug.hpp"

/* Include the Control libraries */
#include "RelativeHeading.h"
#include "Marcelo.h"
#include "Aguiar.h"
#include "Breivik.h"
#include "Fossen.h"
#include "Romulo.h"
#include "Lapierre.h"
#include "ILOS.h"
#include "Pramod.h"
#include "Ravi.hpp"
#include "Samson.h"
#include "PathFollowing.h"
#include "States.h"

/* Include the generated services for the path following */
#include "farol2_path_following/srv/reset_vt.hpp"
#include "farol2_path_following/srv/update_gains_pf.hpp"

/* Include the waypoint service to use when a mission finishes */
#include "farol2_waypoint/srv/send_wp_type1.hpp"
#include "std_srvs/srv/trigger.hpp"

/** 
 * Include the service to set the path mode to closest point (needed for
 * some algorithms)
 */
#include "farol2_planning/srv/reset_path.hpp"
#include "farol2_planning/srv/set_mode.hpp"

/* Define Constants used when starting and stoping the path following */
#define WP_FINISH -3
#define FLAG_IDLE 0
#define FLAG_PF 6

// Topic/service names (short form, remapped in launch file)
static constexpr char TOPIC_SUB_STATE[] = "state";
static constexpr char TOPIC_SUB_PATH_DATA[] = "path_data";
static constexpr char TOPIC_SUB_VC[] = "vc";
static constexpr char TOPIC_SUB_MISSION_STATUS[] = "mission_status";
static constexpr char TOPIC_PUB_MISSION_STATUS[] = "mission_status";
static constexpr char TOPIC_SUB_PAUSE_STATUS[] = "pause_status";
static constexpr char TOPIC_PUB_PFOLLOWING_DEBUG[] = "pfollowing_debug";
static constexpr char TOPIC_PUB_SURGE[] = "surge";
static constexpr char TOPIC_PUB_SWAY[] = "sway";
static constexpr char TOPIC_PUB_YAW[] = "yaw";
static constexpr char TOPIC_PUB_YAW_RATE[] = "yaw_rate";
static constexpr char TOPIC_PUB_RABBIT[] = "rabbit";
static constexpr char TOPIC_PUB_OBSERVER_X[] = "observer_x";
static constexpr char TOPIC_PUB_OBSERVER_Y[] = "observer_y";
static constexpr char SERVICE_START_PF[] = "start_pf";
static constexpr char SERVICE_STOP_PF[] = "stop_pf";
static constexpr char SERVICE_UPDATE_GAINS_PF[] = "update_gains_pf";
static constexpr char SERVICE_MARCELO_PF[] = "marcelo_pf";
static constexpr char SERVICE_AGUIAR_PF[] = "aguiar_pf";
static constexpr char SERVICE_BREIVIK_PF[] = "breivik_pf";
static constexpr char SERVICE_FOSSEN_PF[] = "fossen_pf";
static constexpr char SERVICE_ROMULO_PF[] = "romulo_pf";
static constexpr char SERVICE_LAPIERRE_PF[] = "lapierre_pf";
static constexpr char SERVICE_PRAMOD_PF[] = "pramod_pf";
static constexpr char SERVICE_RAVI_PF[] = "ravi_pf";
static constexpr char SERVICE_SAMSON_PF[] = "samson_pf";
static constexpr char SERVICE_RELATIVE_HEADING_PF[] = "relative_heading_pf";
static constexpr char SERVICE_ILOS_PF[] = "ilos_pf";
static constexpr char SERVICE_RESET_VT_PF[] = "reset_vt_pf";
static constexpr char SERVICE_WP_STANDARD[] = "wp_standard";
static constexpr char SERVICE_RESET_DR[] = "reset_dr";
static constexpr char SERVICE_RESET_PATH[] = "reset_path";
static constexpr char SERVICE_SET_PATH_MODE[] = "set_path_mode";
/**
 * @brief     Path Following Node, where the magic happens 
 * @author    Marcelo Jacinto
 * @author    Joao Quintas
 * @author    Joao Cruz
 * @author    Hung Tuan
 * @version   1.0a
 * @date      2021
 * @copyright MIT
 */
class PathFollowingNode : public rclcpp::Node {

  public:

    /**
     * @brief  The constructor of the path following node
     */
    PathFollowingNode();

    /**
     * @brief The destructor of the path following node
     */
    ~PathFollowingNode();

  private:

    /**
     * @brief Pointer to the Path Following algorithm to use 
     */
    PathFollowing *pf_algorithm_{nullptr};

    /**
     * @brief Auxiliar variables to store the current vehicle state and path values 
     */
    VehicleState vehicle_state_;
    PathState path_state_;
    double vc_timeout_{1.0};
    std::optional<rclcpp::Time> vc_received_;

    /**
     * @brief Auxiliary variables to check whether we have received the first information
     * for intial path position and vehicle state
     */
    bool has_received_vehicle_state{false};
    bool has_received_path_state{false};

    /**
     * @brief Use to store the time-elapsed to be used by the controller
     */
    rclcpp::Time prev_time_;

    /**
     * @brief ROS Services for path following 
     */
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_start_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_stop_srv_;
    rclcpp::Service<farol2_path_following::srv::UpdateGainsPF>::SharedPtr pf_update_gains_srv_;

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_aguiar_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_breivik_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_fossen_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_romulo_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_lapierre_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_pramod_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_ravi_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_samson_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_marcelo_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_relative_heading_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pf_ilos_srv_;

    /* Service to reset the virtual target position */
    rclcpp::Service<farol2_path_following::srv::ResetVT>::SharedPtr pf_reset_vt_srv_;

    /**
     * @brief ROS Services auxiliary to the path following 
     */
    bool selectHorizontalVelocityMode();
    rclcpp::Client<farol2_inner_loop::srv::SetModes>::SharedPtr inner_loop_modes_client_;
    rclcpp::CallbackGroup::SharedPtr inner_loop_client_group_;
    rclcpp::Subscription<farol2_inner_loop::msg::InnerLoopStatus>::SharedPtr inner_loop_status_sub_;
    std::string inner_loop_velocity_mode_;
    std::chrono::steady_clock::time_point inner_loop_status_received_{};
    rclcpp::Client<farol2_planning::srv::SetMode>::SharedPtr set_path_mode_client_;
    rclcpp::Client<farol2_waypoint::srv::SendWpType1>::SharedPtr wp_standard_client_;
    rclcpp::Client<farol2_planning::srv::ResetPath>::SharedPtr reset_path_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr dr_reset_client_;         

    /**
     * @brief ROS publishers attributes
     */
    std::vector<rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr> reference_publishers_;
    std::vector<rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr> publishers_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr mission_status_pub_;  ///< latched
    int published_mission_status_{-1};  ///< What mission_status_pub_ holds latched; -1 for nothing

    /**
     * @brief ROS subscribers attributes
     */
    rclcpp::Subscription<farol2_interfaces::msg::NavigationState>::SharedPtr state_sub_;
    rclcpp::Subscription<farol2_planning::msg::PathData>::SharedPtr path_data_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr vc_sub_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr mission_status_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pause_status_sub_;
    std::optional<bool> paused_;  ///< Empty (not paused) until a driver reports it

    /* Timer for node's callbacks */
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Clock::SharedPtr clock_;


    double node_frequency_;

    /**
     * @brief Switch controller by name. Optionally allow switching while PF is running.
     */
    bool switchController(const std::string &algorithm_name, bool allow_when_running = false);

    PathFollowing *createControllerRelativeHeading();
    PathFollowing *createControllerMarcelo();
    PathFollowing *createControllerAguiar();
    PathFollowing *createControllerBreivik();
    PathFollowing *createControllerFossen();
    PathFollowing *createControllerRomulo();
    PathFollowing *createControllerLapierre();
    PathFollowing *createControllerPramod();
    PathFollowing *createControllerRavi();
    PathFollowing *createControllerSamson();
    PathFollowing *createControllerIlos();

    /**
     * @brief Method to delete the current controller being used
     */
    void deleteCurrentController();

    /**
     * @brief Method to stop the current farol2_path_following 
     */
    void stopAlgorithm();

    /**
     * @brief Method to initialise the ROS part
     */
    void initialiseSubscribers();
    void initialisePublishers();
    void initialiseServices();

    /**
     * @brief Publish a mission status, latched for monitors that connect later
     */
    void publishMissionStatus(int status);

    /**
     * @brief (Re)create the latched mission_status publisher, holding nothing
     */
    void createMissionStatusPublisher();
    void initialiseTimer();

    /**
     * @brief Method where the logic is located in order to update the control law
     *
     * @param event  A TimerEvent from ros
     */
    void timerIterCallback();

    /**
     * @brief Callbacks
     */
    void vcCallback(const std_msgs::msg::Float32 &msg);
    void pathStateCallback(const farol2_planning::msg::PathData &msg);
    void vehicleStateCallback(const farol2_interfaces::msg::NavigationState &msg);
    void missionStatusCallback(const std_msgs::msg::Int8 &msg);
    void pauseStatusCallback(const std_msgs::msg::Bool &msg);

    /**
     * @brief Services callbacks 
     */

    void StartPFService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                        std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    void StopPFService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                        std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    void ResetVirtualTargetService(const std::shared_ptr<farol2_path_following::srv::ResetVT::Request> req,
                                   std::shared_ptr<farol2_path_following::srv::ResetVT::Response> res);
    
    void UpdateGainsPFService(const std::shared_ptr<farol2_path_following::srv::UpdateGainsPF::Request> req,
                              std::shared_ptr<farol2_path_following::srv::UpdateGainsPF::Response> res);

    
    void SetRelativeHeadingService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                                   std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    void SetMarceloService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                           std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    void SetAguiarService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    void SetBreivikService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    void SetFossenService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    void SetRomuloService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    void SetLapierreService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                            std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    void SetPramodService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    void SetRaviService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
              std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    void SetSamsonService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    void SetIlosService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                        std::shared_ptr<std_srvs::srv::Trigger::Response> res);

    /**
     * @brief Service to send a waypoint when the path following stops
     */
    void sendWaypoint(double value);
    
    /**
     * @brief Service to reset the DeadReckoning position when the path following stops
     */
    void sendResetDeadReckoning();
};
