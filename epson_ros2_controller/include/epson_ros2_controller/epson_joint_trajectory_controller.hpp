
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
#include "joint_trajectory_controller/joint_trajectory_controller/joint_trajectory_controller.hpp"
#include "joint_trajectory_controller/joint_trajectory_controller_parameters.hpp"

using namespace std::chrono_literals;

namespace epson_ros2_controller
{

    class EpsonJointTrajectoryController : public joint_trajectory_controller::JointTrajectoryController
    {
    public :
        EpsonJointTrajectoryController();
        ~EpsonJointTrajectoryController();
        
        controller_interface::return_type update(const rclcpp::Time &time, const rclcpp::Duration &period) override;
        
    private : 
        void Epson_update_pids();
        void reset_scaled_time(rclcpp::Time time);
        void tick_scaled_time();
        rclcpp::Time current_scaled_time();
        rclcpp::Time scaled_time_;

    template <typename T>
    void assign_interface_from_point(const T & joint_interface, const std::vector<double> & trajectory_point_interface)
    {
      for (size_t index = 0; index < num_cmd_joints_; ++index)
	{
	  if (!joint_interface[index].get().set_value(trajectory_point_interface[map_cmd_to_joints_[index]]))
	    {
	      RCLCPP_ERROR(
			   get_node()->get_logger(),
			   "Failed to set value for joint '%s' in command interface '%s'. ",
			   command_joint_names_[index].c_str(), joint_interface[index].get().get_name().c_str());
	      return;
	    }
	}
    }
  };
}

