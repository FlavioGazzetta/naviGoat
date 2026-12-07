"""The whole navigation in Gazebo: RTAB-Map, Nav2, our navigation nodes and RViz, with made-up people if you want.

    ros2 launch /workspace/ros/src/simulation/launch/sim_navigation.launch.py mode:=mapping     (first, map the world)
    ros2 launch /workspace/ros/src/simulation/launch/sim_navigation.launch.py scenario:=moving
"""

# ok so this is the robot's navigation, in Gazebo: Nav2 runs with the robot's own params (nav2_params.yaml) and only the
# frames, topics and sensors changed for Gazebo (config/nav2_sim_overrides.yaml), so what works here should work on the
# robot. The people are made up (scenarios/*.yaml): people_node puts them in the costmaps, Gazebo and the lidar don't
# see them. real_people:=true puts real people from the camera's tracker on the simulated map instead.

import os
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml

SIM_DIR = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))  # ros/src/simulation
NAV_DIR = os.path.join(os.path.dirname(SIM_DIR), 'autonomy', 'navigation')
NAV2_PARAMS = os.path.join(NAV_DIR, 'config', 'nav2_params.yaml')
SIM_OVERRIDES = os.path.join(SIM_DIR, 'config', 'nav2_sim_overrides.yaml')
BT_DIR = os.path.join(NAV_DIR, 'behavior_trees')


def merge(base, extra):
    """Put extra's values into base, keeping everything else in base. Both are the nested dicts of a YAML file."""
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)  # both have this section: go inside it
        else:
            base[key] = value  # a value (or a whole new section): extra's wins
    return base


def sim_nav2_params():
    """The robot's Nav2 params with the simulation's changes on top, in a file Nav2 can read."""
    with open(NAV2_PARAMS) as f:
        params = yaml.safe_load(f)
    with open(SIM_OVERRIDES) as f:
        merge(params, yaml.safe_load(f))
    path = os.path.join(tempfile.mkdtemp(prefix='nav2_sim_'), 'nav2_sim_params.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(params, f)
    return path


def value(context, name):
    # a launch argument as text. They only turn into text inside an OpaqueFunction, that's why launch_navigation is one
    return LaunchConfiguration(name).perform(context)


def launch_navigation(context):
    """Our navigation nodes, with this world's places file and the scenario's people."""
    world = os.path.splitext(os.path.basename(value(context, 'world')))[0]  # indoor.sdf -> indoor
    # the people: a file given with fake_people:=, or else the scenario's file (none = nobody)
    people = value(context, 'fake_people')
    if not people:
        people = os.path.join(SIM_DIR, 'scenarios', value(context, 'scenario') + '.yaml')
    # with real people, people_node also listens to the tracker on its own ROS domain (-1 = only ours, as normally)
    tracker_domain = value(context, 'tracker_domain') if value(context, 'real_people') == 'true' else '-1'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(NAV_DIR, 'navigation_nodes', 'launch', 'navigation.launch.py')),
        launch_arguments={
            'places_file': os.path.join(value(context, 'maps_dir'), world + '_places.yaml'),
            'use_sim_time': 'true',  # in Gazebo everything runs on the simulation's clock
            'fake_people': people,
            'tracker_domain': tracker_domain,
        }.items(),
    )]


def generate_launch_description():
    # the same behaviour trees as the robot (no spinning when stuck, keep a valid path...)
    nav2_params = RewrittenYaml(source_file=sim_nav2_params(), param_rewrites={
        'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml': os.path.join(BT_DIR, 'navigate_to_pose_position_only.xml'),
        'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml': os.path.join(BT_DIR, 'navigate_through_poses_no_spin.xml'),
    })

    return LaunchDescription([
        # localisation by default: Nav2 needs a finished map, and saved places only make sense on a map that stays put
        DeclareLaunchArgument('mode', default_value='localisation', choices=['mapping', 'localisation']),
        DeclareLaunchArgument('world', default_value='indoor.sdf'),
        DeclareLaunchArgument('maps_dir', default_value=os.path.join(SIM_DIR, 'maps')),
        DeclareLaunchArgument('scenario', default_value='none', choices=['none', 'static', 'moving', 'group'],
                              description='made-up people, from simulation/scenarios'),
        DeclareLaunchArgument('fake_people', default_value='', description='your own people file instead of a scenario'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(NAV_DIR, 'config', 'robot.rviz'),
                              description="the real robot's RViz, so the simulation looks like the robot"),
        DeclareLaunchArgument('real_people', default_value='false', choices=['true', 'false'],
                              description="real people from the camera's tracker, on the simulated map"),
        DeclareLaunchArgument('sim_domain', default_value='42', description='ROS domain of the simulation, with real_people'),
        DeclareLaunchArgument('tracker_domain', default_value='0', description="ROS domain of the tracker, with real_people"),

        # with real people, the real camera and Gazebo's both publish /camera/..., so everything this file starts goes
        # on its own ROS domain (like a separate network). people_node also listens to the tracker's domain
        # (relay_tracks_from() in people_node.py). This has to come first, so everything started after it gets it
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('sim_domain'),
                               condition=IfCondition(LaunchConfiguration('real_people'))),
        LogInfo(msg=['Real people: the simulation is on ROS domain ', LaunchConfiguration('sim_domain'),
                     '. In other terminals: export ROS_DOMAIN_ID=', LaunchConfiguration('sim_domain')],
                condition=IfCondition(LaunchConfiguration('real_people'))),

        # Gazebo, RTAB-Map and RViz
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(SIM_DIR, 'launch', 'sim_slam.launch.py')),
            launch_arguments={'mode': LaunchConfiguration('mode'), 'world': LaunchConfiguration('world'),
                              'maps_dir': LaunchConfiguration('maps_dir'), 'headless': LaunchConfiguration('headless'),
                              'rviz': LaunchConfiguration('rviz'), 'rviz_config': LaunchConfiguration('rviz_config')}.items(),
        ),
        # Nav2
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])),
            launch_arguments={'params_file': nav2_params, 'use_sim_time': 'true', 'use_composition': 'False'}.items(),
        ),
        # and our nodes
        OpaqueFunction(function=launch_navigation),
    ])
