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
#include "epson_robot_demo/epson_joystick_teleop_demo.hpp"


JoystickTeleopDemo::JoystickTeleopDemo(const rclcpp::Node::SharedPtr& teleop_node)
  : teleop_node_(teleop_node)
{

  enum SPEEDMODEDEF{
    LOW,
    MEDIUM,
    HIGH
  };

  teleop_node->declare_parameter("deadzone",0.1);
  teleop_node->declare_parameter("speed_mode",1);
  teleop_node->declare_parameter("do_bitmask",0);

  teleop_node->get_parameter("do_bitmask",do_bitmask);
  teleop_node->get_parameter("deadzone",deadzone_value);
  teleop_node->get_parameter("speed_mode",speed_mode);

  
  RCLCPP_INFO(Logger, "DeadZone is : %3.1f ~ %3.1f", -std::abs(deadzone_value),std::abs(deadzone_value));
  RCLCPP_INFO(Logger, "DOBitmask is : %hu", do_bitmask);

  cur_command_type=0;
  Pre_Recovery_button=false;

  twist_pub_ = teleop_node->create_publisher<geometry_msgs::msg::TwistStamped>(
    "/servo_node/delta_twist_cmds", 10);

  joint_pub_ = teleop_node->create_publisher<control_msgs::msg::JointJog>(
    "/servo_node/delta_joint_cmds", 10);

  switch_client_ = teleop_node->create_client<moveit_msgs::srv::ServoCommandType>("/servo_node/switch_command_type");

  do_pub_ = teleop_node->create_publisher<epson_robot_msgs::msg::DigitalOutputCommon>(
    "/epson_robot_control/digital_output_common", 10);


  auto sync_param_client_ = std::make_shared<rclcpp::SyncParametersClient>(
    teleop_node,
    "/epson_joint_group_velocity_integrator"
  );

  get_rtmc_mode_client =teleop_node_->create_client<epson_robot_msgs::srv::GetRTMCMode>("/epson_robot_control/get_rtmc_mode");

  while(!sync_param_client_->wait_for_service(std::chrono::seconds(1))){
    if(!rclcpp::ok()){
      RCLCPP_ERROR(Logger, "Interrupted while waiting for service");
      return;
    }
  }

  joint_names = sync_param_client_ -> get_parameter<std::vector<std::string>>("joints");
  num_jnts=joint_names.size();

  double cartesian_linear_speed_coef=0.0;
  double cartesian_angular_speed_coef=0.0;
  double jnt_linear_speed_coef=0.0;
  double jnt_angular_speed_coef=0.0;

  if(speed_mode == SPEEDMODEDEF::LOW){
    cartesian_linear_speed_coef = 0.05;
    cartesian_angular_speed_coef = 0.05;
    jnt_linear_speed_coef = 0.005;
    jnt_angular_speed_coef = 0.05;
    RCLCPP_INFO(Logger, "Speed Mode is Low");
  }else if(speed_mode == SPEEDMODEDEF::MEDIUM){
    cartesian_linear_speed_coef = 0.1;
    cartesian_angular_speed_coef = 0.1;
    jnt_linear_speed_coef = 0.01;
    jnt_angular_speed_coef = 0.1;
    RCLCPP_INFO(Logger, "Speed Mode is Medium");
  }else if(speed_mode == SPEEDMODEDEF::HIGH){
    cartesian_linear_speed_coef = 0.2;
    cartesian_angular_speed_coef = 0.3;
    jnt_linear_speed_coef = 0.03;
    jnt_angular_speed_coef = 0.2;
    RCLCPP_INFO(Logger, "Speed Mode is High");
  }

  cartesian_speed_coef = {cartesian_linear_speed_coef,cartesian_linear_speed_coef,cartesian_linear_speed_coef,
                          cartesian_angular_speed_coef,cartesian_angular_speed_coef,cartesian_angular_speed_coef};

  if(num_jnts == 4){
    jnt_speed_coef = {jnt_angular_speed_coef,jnt_angular_speed_coef,jnt_linear_speed_coef,jnt_angular_speed_coef};
  }else if(num_jnts == 6){
    jnt_speed_coef.assign(num_jnts,jnt_angular_speed_coef);
  }

  joy_sub_ = teleop_node->create_subscription<sensor_msgs::msg::Joy>(
    "/joy",10, std::bind(&JoystickTeleopDemo::joycallback, this, std::placeholders::_1));

  while(! switch_client_->wait_for_service(std::chrono::seconds(1))){
    if(!rclcpp::ok()){
      RCLCPP_ERROR(Logger, "Interrupted while waiting for service");
      return;
    }
  }

  last_press_time = teleop_node_->now();

}

JoystickTeleopDemo::~JoystickTeleopDemo()
{
  ;
}

void JoystickTeleopDemo::DeadZone(std::vector<double>& vel)
{
  for(int i=0; i<6 ;i++){
    if(abs(vel[i]) < abs(deadzone_value)) vel[i]=0.0;
  }
}

bool JoystickTeleopDemo::Is_ValidateInput(const sensor_msgs::msg::Joy::SharedPtr msg)
{
  for(long unsigned int i=0; i<6 ;i++)
    if(std::abs(msg->axes[i]) > 1.0){return false;};
  for(long unsigned int i=9; i<11 ;i++)
    if(std::abs(msg->buttons[i]) > 1.0) {return false;};

  return true;
  
}

void JoystickTeleopDemo::joycallback(const sensor_msgs::msg::Joy::SharedPtr msg)
{

  std::vector<double> ref_vel;
  unsigned short jnt_max=6;

  ref_vel.assign(jnt_max,0.0);

  if(!Is_ValidateInput(msg)) {
    RCLCPP_FATAL(Logger, "Invalid input detected.Exiting the program.");
    rclcpp::shutdown();
  }

  bool Current_Recovery_button=msg->buttons[6];

  if(!Pre_Recovery_button && Current_Recovery_button)
  {
    auto now = teleop_node_->now();

    if((now - last_press_time).seconds() > 5.0)
    { 
      RecoveryReq();
      last_press_time = now;
    }
  }

  Pre_Recovery_button=Current_Recovery_button;

  for(int i=0; i<jnt_max; i++){
      if(i < 4) ref_vel[i]=msg->axes[i];
      if(i == 4) ref_vel[i] = msg->axes[i] + (-msg->axes[i+1]);
      if(i == 5){
        if(msg->buttons[9])  ref_vel[i] += 1.0;
        if(msg->buttons[10])  ref_vel[i] += -1.0;
      } 
  }

  DeadZone(ref_vel);  

  bool jnt_mode=(msg->buttons[1]==1 || msg->buttons[13]==1);

  if(jnt_mode){

    if(cur_command_type != 1){
	    auto req = std::make_shared<moveit_msgs::srv::ServoCommandType::Request>();
	    req->command_type = moveit_msgs::srv::ServoCommandType::Request::JOINT_JOG;
	    switch_client_->async_send_request(req);

	    RCLCPP_INFO(Logger, "Switched to JOINT_JOG");
	    cur_command_type = 1;
    }

    std::swap(ref_vel[2],ref_vel[3]);

    ref_vel.resize(num_jnts);
    for(int i=0; i<num_jnts; i++) {
      ref_vel[i] *= jnt_speed_coef[i];
    }
    
    control_msgs::msg::JointJog msg;
    msg.header.stamp = teleop_node_->get_clock()->now();
    msg.joint_names = joint_names;
    msg.velocities = ref_vel;
    joint_pub_->publish(msg);

  }else{

    if(cur_command_type != 2){
	    auto req = std::make_shared<moveit_msgs::srv::ServoCommandType::Request>();
	    req->command_type = moveit_msgs::srv::ServoCommandType::Request::TWIST;
	    switch_client_->async_send_request(req);
	    RCLCPP_INFO(Logger, "Switched to TWIST");
	    cur_command_type = 2;
    }

    for(int i=0; i<6; i++) ref_vel[i] *= cartesian_speed_coef[i];

    geometry_msgs::msg::TwistStamped msg{};
    msg.header.stamp = teleop_node_->get_clock()->now();
    msg.header.frame_id = "base_link";
    msg.twist.linear.x = ref_vel[0];
    msg.twist.linear.y = -ref_vel[1];
    msg.twist.linear.z = ref_vel[3];
    if(num_jnts == 6) msg.twist.angular.x = ref_vel[2];
    if(num_jnts == 6) msg.twist.angular.y = ref_vel[4];
    msg.twist.angular.z = ref_vel[5];

    twist_pub_->publish(msg);

  }

  bool on_do =(msg->buttons[2]==1);
  if(on_do){
    epson_robot_msgs::msg::DigitalOutputCommon do_msg;
    do_msg.worddata=do_bitmask;
    do_pub_->publish(do_msg);
  }

  bool off_do =(msg->buttons[0]==1);
  if(off_do){
    epson_robot_msgs::msg::DigitalOutputCommon do_msg;
    do_msg.worddata=0;
    do_pub_->publish(do_msg);
  }

}

void JoystickTeleopDemo::RecoveryReq()
{

  std::shared_ptr<epson_robot_msgs::srv::GetRTMCMode::Request>
	  get_rtmc_mode_request =
			std::make_shared<epson_robot_msgs::srv::GetRTMCMode::Request>();

  get_rtmc_mode_client->async_send_request(get_rtmc_mode_request,std::bind(&JoystickTeleopDemo::RecoverReqCB,this,std::placeholders::_1));
  
}

void JoystickTeleopDemo::RecoverReqCB(rclcpp::Client<epson_robot_msgs::srv::GetRTMCMode>::SharedFuture future)
{
  const uint8_t DISABLE_RTMC_MODE = 0;
  auto response = future.get();
  
  if(response->res == epson_rtmc_client::CLIENT_SUCCESS && response->rtmc_mode == DISABLE_RTMC_MODE)
  {

      //Transition the hardware component to the deactivate state
      controller_manager_activate(false);

      //Transition the hardware component to the activate state
	    controller_manager_activate(true);

  }


}


void JoystickTeleopDemo::controller_manager_activate(bool active)
{
		rclcpp::Client<controller_manager_msgs::srv::SetHardwareComponentState>::SharedPtr
			controller_manager_activate_client =
			teleop_node_->create_client
			<controller_manager_msgs::srv::SetHardwareComponentState>
			("/controller_manager/set_hardware_component_state");

		
		while(!controller_manager_activate_client->wait_for_service
			   (std::chrono::seconds(1))){
			if(!rclcpp::ok()){
				RCLCPP_FATAL(Logger,
							 "[controller_manager_activate_client] Interrupted while waiting for the service.");
				exit(ERROR_CONTROLLER_MANAGER_ACTIVATE_CLIENT_TIMEOUT);
			}
			RCLCPP_WARN(Logger,
						"[controller_manager_activate_client] service not available, waiting again...");
		}
	
		std::shared_ptr<controller_manager_msgs::srv::SetHardwareComponentState::Request>
			controller_manager_activate_request =
			std::make_shared<controller_manager_msgs::srv::SetHardwareComponentState::Request>();
		controller_manager_activate_request->name = "EPSON_ROBOT";
		if(true == active){
			controller_manager_activate_request->target_state.id =
				lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;

			controller_manager_activate_request->target_state.label =
				hardware_interface::lifecycle_state_names::ACTIVE;
		}else{
			controller_manager_activate_request->target_state.id =
				lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;

			controller_manager_activate_request->target_state.label =
				hardware_interface::lifecycle_state_names::INACTIVE;
		}

		
		auto controller_manager_activate_result_ =
			controller_manager_activate_client->async_send_request
			(controller_manager_activate_request);

		return;
}
