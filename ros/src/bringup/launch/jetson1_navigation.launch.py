"""Everything Jetson 1 runs, headless, in one launch: the base, lidar, RTAB-Map, Nav2 and our navigation nodes, the
handle, the wristband, and the mode and map managers. Opens the map it was on last time. Voice, YOLO, the LLM and the
camera run on Jetson 2 (jetson2_perception.launch.py). RViz runs on the laptop over the cable, as before.

    ros2 launch /workspace/ros/src/bringup/launch/jetson1_navigation.launch.py
    ros2 launch /workspace/ros/src/bringup/launch/jetson1_navigation.launch.py map:=corridor
    ros2 launch /workspace/ros/src/bringup/launch/jetson1_navigation.launch.py camera:=true     the camera is plugged into this
                                              Jetson: its driver, YOLO and the people tracker start here too
"""

# ok so before, every test needed its own command with the right flags and a database_path, typed in over SSH. This
# starts everything on Jetson 1, all of it on, and two nodes do what used to need a relaunch:
#   - mode_manager.py: manual driving (a teleop) or auto (Nav2), switched by "Pete, manual mode"
#   - map_manager.py: which map, mapping or localisation, switched on /navigation/use_map and /navigation/map_mode
# From Jetson 2, over the Ethernet cable, come the people (/social_perception/tracks), the voice commands
# (/middleman/mode) and the depth image for the camera obstacles. Each part can still be turned off with :=false.

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# where the sources are, ros/src. Started by its path, or from install/ built with --symlink-install, this file really
# is in ros/src/bringup/launch. A plain colcon build copies it to <workspace>/install/bringup/share/bringup/launch
# instead (that's how the Jetson's workspace is built), so then the sources are in the workspace install/ is in
LAUNCH_DIR = os.path.dirname(os.path.realpath(__file__))
SRC_DIR = os.path.abspath(os.path.join(LAUNCH_DIR, '..', '..'))  # ros/src
if not os.path.isdir(os.path.join(SRC_DIR, 'autonomy')):
    workspace = os.path.abspath(os.path.join(LAUNCH_DIR, '..', '..', '..', '..', '..'))  # 5 folders up from launch/
    SRC_DIR = os.path.join(workspace, 'ros', 'src')
NAV_LAUNCH = os.path.join(SRC_DIR, 'autonomy', 'navigation', 'navigation_nodes', 'launch', 'navigation_robot.launch.py')
NODES_DIR = os.path.join(SRC_DIR, 'autonomy', 'navigation', 'navigation_nodes')
# the maps: one RTAB-Map database per map (lab.db), its places next to it (lab_places.yaml). /workspace/map in the container
MAPS_DIR = os.path.abspath(os.path.join(SRC_DIR, '..', '..', 'map'))
# the handle's serial port: /dev/handle when the container maps it (--device=/dev/ttyACM0:/dev/handle). With
# -v /dev:/dev that name doesn't exist, so use the port the handle shows up as
HANDLE_PORT = '/dev/handle' if os.path.exists('/dev/handle') else '/dev/ttyACM0'

# the same map name rules as map_manager.py ("The Lab map" -> lab), so the launch and the node agree on file names
sys.path.insert(0, NODES_DIR)
from map_manager import last_map, map_name, prepare_map  # noqa: E402 (needs the path above)


def value(context, name):
    # a launch argument as text. They only turn into text inside an OpaqueFunction, that's why launch_jetson1 is one
    return LaunchConfiguration(name).perform(context)


def launch_jetson1(context):
    """Everything that depends on which map we open."""
    maps_dir = value(context, 'maps_dir')
    os.makedirs(maps_dir, exist_ok=True)
    # the map asked for, or else the one the robot was on last time (current_map.txt, written by map_manager.py)
    name = map_name(value(context, 'map')) or last_map(maps_dir)
    database = os.path.join(maps_dir, name + '.db')
    # a map damaged by switching the robot off would crash RTAB-Map: put its last good copy back, or start it again
    state = prepare_map(maps_dir, name)
    notice = ''
    if state == 'restored':
        notice = f'The {name} map was damaged when I was switched off. I went back to an older copy.'
    elif state == 'lost':
        notice = f'The {name} map was damaged when I was switched off. I am starting it again from here.'
    if notice:
        print(f'[jetson1_navigation] {notice}')
    # a map we already have is opened to localise on it, a new one is mapped. map_mode:= can force one (e.g. mapping,
    # to extend an existing map)
    mode = value(context, 'map_mode')
    if not mode:
        if os.path.exists(database):
            mode = 'localisation'
        else:
            mode = 'mapping'

    # base, lidar, RTAB-Map, Nav2 and our navigation nodes. scoped=True keeps these arguments inside this include
    navigation = GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(NAV_LAUNCH),
        launch_arguments={
            'database_path': database,
            'mode': mode,
            'use_lidar': value(context, 'use_lidar'),
            'camera_obstacles': value(context, 'camera_obstacles'),
            'local_obstacles': value(context, 'local_obstacles'),
            'filter': value(context, 'filter'),
            # the camera, YOLO and the people tracker are on Jetson 2: start none of them here. With camera:=true the
            # camera is plugged into this Jetson and all three start here (SLAM stays on the lidar)
            'use_depth_camera': 'false',
            'social': value(context, 'camera'),
            'start_femto': value(context, 'camera'),
        }.items(),
    )])

    # the two managers, run like our other navigation nodes (python3 <file>, no rebuild needed)
    map_manager = ExecuteProcess(
        cmd=['python3', os.path.join(NODES_DIR, 'map_manager.py'), '--ros-args',
             '-p', f'maps_dir:={maps_dir}', '-p', f'map:={name}', '-p', f'mode:={mode}',
             *(['-p', f'notice:="{notice}"'] if notice else [])],
        output='screen')
    mode_manager = ExecuteProcess(cmd=['python3', os.path.join(NODES_DIR, 'mode_manager.py')], output='screen')
    # person following, without Nav2: in follow mode it drives after the person like a joystick, through mode_manager
    person_follower = ExecuteProcess(cmd=['python3', os.path.join(NODES_DIR, 'person_follower.py')], output='screen')

    print(f'[jetson1_navigation] map {name} ({mode}): {database}')
    return [navigation, map_manager, mode_manager, person_follower]


def generate_launch_description():
    return LaunchDescription([
        # which map: a name like "lab" (the file is <maps_dir>/lab.db). Empty = the one the robot was on last time
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('maps_dir', default_value=MAPS_DIR),
        DeclareLaunchArgument('map_mode', default_value='', choices=['', 'mapping', 'localisation'],
                              description='empty: localisation on an existing map, mapping on a new one'),
        # everything on Jetson 1 is on by default; each part can be turned off with :=false
        DeclareLaunchArgument('use_lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_obstacles', default_value='true', choices=['true', 'false'],
                              description="low obstacles from the camera (Jetson 2's depth image) in the costmaps"),
        DeclareLaunchArgument('camera', default_value='false', choices=['true', 'false'],
                              description='true: the camera is plugged into this Jetson. Starts its driver, the YOLO server '
                                          '(open to Jetson 2 on port 8767) and the people tracker here; Jetson 2 then runs '
                                          'with camera:=false yolo_url:=http://<this Jetson>:8767'),
        DeclareLaunchArgument('local_obstacles', default_value='true', choices=['true', 'false'],
                              description='false: only the map and people in the costmaps, no lidar or camera obstacles'),
        DeclareLaunchArgument('filter', default_value='rear', choices=['rear', 'object', 'deskew', 'none'],
                              description="the mapping cloud's filter (rear: without the handle behind the robot)"),
        # changed until new handle printed 
        DeclareLaunchArgument('handle', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('handle_port', default_value=HANDLE_PORT),
        DeclareLaunchArgument('wristband', default_value='true', choices=['true', 'false']),
        # the combined handle (vibration, touch and joystick on one ESP): on by default. Only one of handle_combined,
        # handle and joystick can be on at a time, as they all open the same port
        DeclareLaunchArgument('handle_combined', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('joystick', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('joystick_port', default_value='/dev/ttyACM0'),


        OpaqueFunction(function=launch_jetson1),
        # the handle (its vibration, and whether it's held) and the wristband (its vibration, over Bluetooth)
        Node(package='handle_nodes', executable='serial_bridge', output='screen',
             parameters=[{'port': LaunchConfiguration('handle_port')}],
             condition=IfCondition(LaunchConfiguration('handle'))),
        Node(package='wristband_nodes', executable='ble_bridge', output='screen',
             condition=IfCondition(LaunchConfiguration('wristband'))),
        # the joystick for manual mode: speeds on /cmd_vel_teleop, mode_manager uses them only in manual mode
        Node(package='handle_nodes', executable='joystick_manualmode', output='screen',
             parameters=[{'port': LaunchConfiguration('joystick_port')}],
             condition=IfCondition(LaunchConfiguration('joystick'))),
        # the combined handle: one node for vibration (/handle/vibration), touch (/handle/held) and joystick (/cmd_vel_teleop)
        Node(package='handle_nodes', executable='handle_combined', output='screen',
             parameters=[{'port': LaunchConfiguration('handle_port')}],
             condition=IfCondition(LaunchConfiguration('handle_combined'))),
    ])
