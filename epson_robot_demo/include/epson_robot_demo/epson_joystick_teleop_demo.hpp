/*
  Copyright 2025 Seiko Epson Corporation

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

       http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.
*/

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_client.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <control_msgs/msg/joint_jog.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include "epson_robot_msgs/msg/digital_output_common.hpp"

#include "epson_robot_msgs/srv/get_rtmc_mode.hpp"
#include "rtmc/rtmc_definition.h"
#include "rtmc/rtmc_client.h"
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/client.hpp>
#include <controller_manager_msgs/srv/set_hardware_component_state.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <hardware_interface/types/lifecycle_state_names.hpp>
#include <rclcpp/wait_for_message.hpp>

#define ERROR_CONTROLLER_MANAGER_ACTIVATE_CLIENT_TIMEOUT (-10)
#define ERROR_CONTROLLER_MANAGER_ACTIVATE_SEND_REQUEST (-11)


class JoystickTeleopDemo
{
    private:
    rclcpp::Node::SharedPtr teleop_node_;

    public:

    explicit JoystickTeleopDemo(const rclcpp::Node::SharedPtr& teleop_node);
    ~JoystickTeleopDemo();
    JoystickTeleopDemo(const JoystickTeleopDemo&) =delete;
    JoystickTeleopDemo& operator=(const JoystickTeleopDemo&) =delete;

    private:

    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
    rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr joint_pub_;
    rclcpp::Subscription <sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_client_;
    rclcpp::Publisher<epson_robot_msgs::msg::DigitalOutputCommon>::SharedPtr do_pub_;

    rclcpp::Client<epson_robot_msgs::srv::GetRTMCMode>::SharedPtr get_rtmc_mode_client;

    const rclcpp::Logger Logger = rclcpp::get_logger("epson_joystick_teleop_demo");
    void start_servo();
    void joycallback(const sensor_msgs::msg::Joy::SharedPtr msg);
    void DeadZone(std::vector<double>& vel);
    bool Is_ValidateInput(const sensor_msgs::msg::Joy::SharedPtr msg);


    std::vector<double> cartesian_speed_coef;
    std::vector<double> jnt_speed_coef;

    double deadzone_value;
    unsigned short do_bitmask;
    unsigned short speed_mode;
    std::vector<std::string> joint_names;
    unsigned short num_jnts;

    void RecoveryReq();
    void RecoverReqCB(rclcpp::Client<epson_robot_msgs::srv::GetRTMCMode>::SharedFuture future);
    void controller_manager_activate(bool active);
    bool Pre_Recovery_button;
    rclcpp::Time last_press_time;

};


