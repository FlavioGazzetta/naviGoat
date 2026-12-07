"""Gazebo, RTAB-Map and RViz: map a world, or localise on a saved map. Drive with the keyboard.

    ros2 launch /workspace/ros/src/simulation/launch/sim_slam.launch.py                      (mapping)
    ros2 launch /workspace/ros/src/simulation/launch/sim_slam.launch.py mode:=localisation
"""

# the same RTAB-Map launch as the robot (autonomy/slam/launch/slam.launch.py), with the simulation's settings on top
# (config/rtabmap_sim.yaml). The map of each world is saved as maps/<world>.db, e.g. maps/indoor.db.
# sim_navigation.launch.py adds Nav2 and our navigation nodes on top of this.

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

SIM_DIR = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))  # ros/src/simulation
SLAM_DIR = os.path.join(os.path.dirname(SIM_DIR), 'autonomy', 'slam')


def value(context, name):
    # a launch argument as text. They only turn into text inside an OpaqueFunction, that's why launch_slam is one
    return LaunchConfiguration(name).perform(context)


def launch_slam(context):
    """RTAB-Map, with the map file of the world we're in."""
    world = os.path.splitext(os.path.basename(value(context, 'world')))[0]  # indoor.sdf -> indoor
    database = os.path.join(value(context, 'maps_dir'), world + '.db')
    # which lidar cloud RTAB-Map reads: the raw one, or the deskewed / moving-objects-removed one (filter:=)
    scan_cloud = {'none': '/unilidar/cloud', 'deskew': '/unilidar/cloud/deskewed',
                  'object': '/unilidar/cloud_static'}[value(context, 'filter')]
    print(f'[sim_slam] {value(context, "mode")} on {database}')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(SLAM_DIR, 'launch', 'slam.launch.py')),
        launch_arguments={
            'mode': value(context, 'mode'),
            'database_path': database,
            'config_file': os.path.join(SIM_DIR, 'config', 'rtabmap_sim.yaml'),
            'use_sim_time': 'true',
            'use_rgbd': value(context, 'use_rgbd'),
            'scan_cloud_topic': scan_cloud,
        }.items(),
    )]


def generate_launch_description():
    filter_on = PythonExpression(["'", LaunchConfiguration('filter'), "' != 'none'"])
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'localisation']),
        DeclareLaunchArgument('world', default_value='indoor.sdf', description='a file in simulation/worlds'),
        DeclareLaunchArgument('maps_dir', default_value=os.path.join(SIM_DIR, 'maps'),
                              description='where the maps are saved, <world>.db'),
        DeclareLaunchArgument('use_rgbd', default_value='true', description='the camera in RTAB-Map too'),
        DeclareLaunchArgument('filter', default_value='none', choices=['none', 'deskew', 'object'],
                              description='deskew: correct the lidar for the robot moving; object: also remove what moves'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false'],
                              description='true on a machine without a screen: Gazebo server only'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(SIM_DIR, 'config', 'mapping.rviz')),

        # Gazebo and the robot
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(SIM_DIR, 'launch', 'sim_world.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world'), 'use_rgbd': LaunchConfiguration('use_rgbd'),
                              'headless': LaunchConfiguration('headless')}.items(),
        ),
        # the lidar filters, the same as on the robot (filter:=deskew or object)
        Node(package='rtabmap_util', executable='lidar_deskewing', name='lidar_deskewing', output='screen',
             parameters=[{'fixed_frame_id': 'pioneer3at/odom', 'use_sim_time': True}],
             remappings=[('input_cloud', '/unilidar/cloud')],
             condition=IfCondition(filter_on)),
        ExecuteProcess(
            cmd=['python3', os.path.join(SLAM_DIR, 'dynamic_object_filter.py'),
                 '--pointcloud-topic', '/unilidar/cloud/deskewed', '--output-topic', '/unilidar/cloud_static',
                 '--algorithm', 'range', '--fixed-frame', 'pioneer3at/odom', '--range-window', '3'],
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('filter'), "' == 'object'"])),
            output='screen'),
        OpaqueFunction(function=launch_slam),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', LaunchConfiguration('rviz_config')], parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
