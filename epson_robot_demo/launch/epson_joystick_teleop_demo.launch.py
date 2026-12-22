""" Launch file for running the epson joystick teleop  demo program"""

#  Copyright 2025 Seiko Epson Corporation
#
#   Licensed under the Apache License, Version 2.0 (the "License");
#   you may not use this file except in compliance with the License.
#   You may obtain a copy of the License at
#
#       http://www.apache.org/licenses/LICENSE-2.0
#
#   Unless required by applicable law or agreed to in writing, software
#   distributed under the License is distributed on an "AS IS" BASIS,
#   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#   See the License for the specific language governing permissions and
#   limitations under the License.

from launch_ros.actions import Node
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument


def generate_launch_description():
    # Set specific arguments -----------------------------------------------------------

    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument("speed_mode", default_value="1",  description="Parameter for setting the robot motion speed.")
    )

    declared_arguments.append(
        DeclareLaunchArgument("deadzone", default_value="0.1",description="Deadzone threshold.")
    )

    declared_arguments.append(
        DeclareLaunchArgument("do_bitmask", default_value="0",description="Bitmask for standard I/O output.")
    )

    lc_speed_mode = LaunchConfiguration("speed_mode")
    lc_deadzone = LaunchConfiguration("deadzone")
    lc_do_bitmask = LaunchConfiguration("do_bitmask")

    demo_joystick_teleop_params = {
        'speed_mode': lc_speed_mode,
        'deadzone': lc_deadzone,
        'do_bitmask': lc_do_bitmask,
    }

    game_controller_node = Node(
        package="joy",
        executable="game_controller_node",
        name="game_controller_node",
        parameters=[{
            'deadzone': 0.0,
        }],
        output="screen"
    )

    teleop_node = Node(
        package="epson_robot_demo",
        executable="epson_joystick_teleop_demo",
        parameters=[
            demo_joystick_teleop_params],
        output="screen"
    )

    return LaunchDescription(declared_arguments + [game_controller_node, teleop_node])
