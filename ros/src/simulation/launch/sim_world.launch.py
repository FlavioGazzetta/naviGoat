"""Gazebo with the Pioneer in it, and nothing else: drive it with the keyboard.

    ros2 launch /workspace/ros/src/simulation/launch/sim_world.launch.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/model/pioneer3at/cmd_vel
"""

# the robot is the real one's model (bringup/description/pioneer3at_lidar.xacro) plus Gazebo's lidar and camera, from
# description/pioneer3at_lidar.xacro. The bridge (config/gazebo_bridge.yaml) turns Gazebo's topics into ROS ones with
# the robot's names (/unilidar/cloud, /camera/..., /odom). sim_slam.launch.py adds RTAB-Map on top of this.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SIM_DIR = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))  # ros/src/simulation


def generate_launch_description():
    p2os_share = get_package_share_directory('p2os_urdf')
    # value_type=str: the URDF is text. Without it, launch reads it as YAML and fails on any ": " in it, comments included
    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(SIM_DIR, 'description', 'pioneer3at_lidar.xacro'),
                 ' use_rgbd:=', LaunchConfiguration('use_rgbd')]),
        value_type=str)
    world = PathJoinSubstitution([SIM_DIR, 'worlds', LaunchConfiguration('world')])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='indoor.sdf', description='a file in simulation/worlds'),
        DeclareLaunchArgument('use_rgbd', default_value='true', description='false: no camera in Gazebo'),
        # headless:=true for a machine without a screen: only Gazebo's server, no window, and the lidar and camera
        # rendered with EGL on the GPU instead of through a display
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(p2os_share)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(SIM_DIR, 'models')),
        ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='screen',
                       condition=UnlessCondition(LaunchConfiguration('headless'))),
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', '--headless-rendering', world], output='screen',
                       condition=IfCondition(LaunchConfiguration('headless'))),

        # the robot model, its wheels, and Gazebo's base frame joined to the robot's
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, 'publish_frequency': 30.0, 'use_sim_time': True}]),
        Node(package='p2os_urdf', executable='p2os_publisher_3at', name='wheel_publisher', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='tf2_ros', executable='static_transform_publisher', output='screen',
             arguments=['--frame-id', 'pioneer3at/base_link', '--child-frame-id', 'base_link']),
        # put the robot in the world, and connect Gazebo's topics to ROS
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'pioneer3at', '-topic', 'robot_description', '-z', '0.051']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(SIM_DIR, 'config', 'gazebo_bridge.yaml')}]),
    ])
