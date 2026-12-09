"""The whole navigation pipeline on the real robot: the base (with the motors turned on), the lidar and RTAB-Map
(from slam/launch/mapping.launch.py), Nav2, and the navigation nodes.

Map first (mode:=mapping, the default), then navigate on the saved map:

    ros2 launch /workspace/ros/src/autonomy/navigation/navigation_nodes/launch/navigation_robot.launch.py \
        database_path:=/workspace/ros/src/bringup/maps/lab.db
    ros2 launch /workspace/ros/src/autonomy/navigation/navigation_nodes/launch/navigation_robot.launch.py \
        database_path:=/workspace/ros/src/bringup/maps/lab.db mode:=localisation

The places are kept next to the map: lab.db -> lab_places.yaml. Only save places in localisation mode, on a finished
map: in mapping mode the map can still shift.

The base and lidar ports are found by themselves: /dev/pioneer and /dev/unilidar if the container maps them, otherwise
the /dev/serial/by-id/ names (container started with -v /dev:/dev, as in the navigation README). If the base or the
lidar still don't connect (SYNC failed, Setup() failed), check `ls -l /dev/serial/by-id/` and set pioneer_port:= and
lidar_port:= by hand.
"""

# everything for the real robot in one command: the base from bringup (so the motors get turned on), the team's
# slam/launch/mapping.launch.py for the lidar and RTAB-Map (its own base is switched off), Nav2 with the real-robot
# params, and our nodes from navigation.launch.py

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import AndSubstitution, IfElseSubstitution, LaunchConfiguration, OrSubstitution, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml

LAUNCH_DIR = os.path.dirname(os.path.realpath(__file__))  # navigation_nodes/launch
SRC_DIR = os.path.abspath(os.path.join(LAUNCH_DIR, '..', '..', '..', '..'))  # ros/src
NAV2_PARAMS = os.path.join(SRC_DIR, 'autonomy', 'navigation', 'config', 'nav2_params.yaml')
# Behaviour trees without the Spin / BackUp recoveries: when Nav2 is stuck the robot stops and waits instead of turning
# on the spot. The params file can't hold a relative path, so the absolute one is written in at launch
BT_DIR = os.path.join(SRC_DIR, 'autonomy', 'navigation', 'behavior_trees')
# Every goal is position-only (AF): the robot stops where it arrives, facing the way it came in, and never turns on the
# spot to a heading at the end. That was already so for places_node's goals; now also for RViz's 2D Goal Pose, person
# following and the GPS goals. navigate_to_pose_no_spin.xml (the heading kept) is still there to switch back to
BT_REWRITES = {
    'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml': os.path.join(BT_DIR, 'navigate_to_pose_position_only.xml'),
    'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml': os.path.join(BT_DIR, 'navigate_through_poses_no_spin.xml'),
}
# The serial ports. /dev/pioneer and /dev/unilidar only exist when the container maps them (--device ...:/dev/pioneer).
# With -v /dev:/dev (the README's container, for the camera) they don't, so use the /dev/serial/by-id/ names: they always
# point at the right USB adapter, whichever /dev/ttyUSB number it got at boot
BY_ID = '/dev/serial/by-id/'
PIONEER_BY_ID = BY_ID + 'usb-Prolific_Technology_Inc._USB-Serial_Controller_CWDZb2A4517-if00-port0'
LIDAR_BY_ID = BY_ID + 'usb-Silicon_Labs_CP2104_USB_to_UART_Bridge_Controller_02AF3CBD-if00-port0'
PIONEER_PORT = '/dev/pioneer' if os.path.exists('/dev/pioneer') else PIONEER_BY_ID
LIDAR_PORT = '/dev/unilidar' if os.path.exists('/dev/unilidar') else LIDAR_BY_ID
PERCEPTION_DIR = os.path.join(SRC_DIR, 'autonomy', 'perception')
PEOPLE_DIR = os.path.join(PERCEPTION_DIR, 'social_perception', 'femto_id_velocity_tracker')


def social_nav():
    """Starts the YOLO server and Enid's people tracker with social:=true. The tracker publishes
    /social_perception/tracks for people_node. Needs the PETE=true image, the GPU and the camera."""
    social = IfCondition(LaunchConfiguration('social'))
    return [
        # YOLO, loaded once, asked over HTTP by the tracker (http://127.0.0.1:8767). --host 0.0.0.0: other machines can
        # ask it too, so Pete on Jetson 2 uses this one (yolo_url:=http://<this Jetson>:8767) and loads none of its own
        ExecuteProcess(cmd=['python3', '-u', os.path.join(PERCEPTION_DIR, 'yolo_server.py'), '--host', '0.0.0.0'], output='screen', condition=social),
        # the tracker, with the same options as in jetson2_perception.launch.py. Its own Python (the image's SOCIAL=true layer), run from
        # its folder so the YOLO weights saved there are reused
        ExecuteProcess(cmd=['/opt/people_env/bin/python3', '-u', 'femto_track_people.py', '--yolo-url', 'http://127.0.0.1:8767',
                            '--imgsz', '320', '--conf', '0.40', '--max-age', '1.0', '--no-plot'],
                       cwd=PEOPLE_DIR, output='screen', condition=social),
    ]


def launch_navigation_nodes(context):
    # the places file goes next to the map: /x/lab.db -> /x/lab_places.yaml. launch arguments only turn into text
    # inside an OpaqueFunction, that's why this is a separate function
    database = LaunchConfiguration('database_path').perform(context)
    places = LaunchConfiguration('places_file').perform(context) or os.path.splitext(database)[0] + '_places.yaml'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(LAUNCH_DIR, 'navigation.launch.py')),
        launch_arguments={'places_file': places, 'use_sim_time': 'false'}.items(),
    )]


def require_navigation_sensor(context):
    raise RuntimeError('Enable use_lidar:=true or use_depth_camera:=true for navigation')


def generate_launch_description():
    use_lidar = LaunchConfiguration('use_lidar')
    use_depth_camera = LaunchConfiguration('use_depth_camera')
    camera_obstacles = LaunchConfiguration('camera_obstacles')
    lidar_sources = 'lidar lidar_clearing'  # the obstacle layer's sources in nav2_params.yaml
    depth_sources = 'depth_camera depth_camera_clearing'
    # Both costmaps get the same sensors, so the planner plans round what the controller sees (AE).
    # local_obstacles:=false gives both obstacle layers no sensor at all (not even subscribed, so no CPU spent on the
    # clouds): the costmaps then only have the map, the people (social layer) and their inflation
    local_sources = 'local_costmap.local_costmap.ros__parameters.obstacle_layer.observation_sources'
    global_sources = 'global_costmap.global_costmap.ros__parameters.obstacle_layer.observation_sources'
    local_obstacles = LaunchConfiguration('local_obstacles')
    # lidar only
    lidar_only = IfElseSubstitution(local_obstacles, if_value=lidar_sources, else_value='')
    nav2_params = RewrittenYaml(
        source_file=NAV2_PARAMS,
        param_rewrites={
            **BT_REWRITES,
            local_sources: lidar_only,
            global_sources: lidar_only,
        },
    )
    # lidar and camera (or the camera alone with use_lidar:=false)
    with_camera = IfElseSubstitution(local_obstacles, else_value='', if_value=IfElseSubstitution(
        use_lidar, if_value=f'{lidar_sources} {depth_sources}', else_value=depth_sources))
    depth_nav2_params = RewrittenYaml(
        source_file=NAV2_PARAMS,
        param_rewrites={
            **BT_REWRITES,
            local_sources: with_camera,
            global_sources: with_camera,
        },
    )

    return LaunchDescription([
        DeclareLaunchArgument('database_path', description='RTAB-Map database: a new file to make a map, an existing one to continue or navigate on it'),
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'localisation']),
        DeclareLaunchArgument('places_file', default_value='', description='default: next to the map, <map>_places.yaml'),
        DeclareLaunchArgument('pioneer_port', default_value=PIONEER_PORT, description='default: /dev/pioneer if it exists, else the by-id name'),
        DeclareLaunchArgument('lidar_port', default_value=LIDAR_PORT, description='default: /dev/unilidar if it exists, else the by-id name'),
        DeclareLaunchArgument('filter', default_value='rear', choices=['rear', 'object', 'deskew', 'none'],
                              description='rear removes the rear 90 degrees from the mapping cloud, object filters moving objects'),
        DeclareLaunchArgument('enable_motors', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('base_cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('rviz', default_value='false', description="RTAB-Map's RViz on the Jetson (heavy: better on the laptop)"),
        DeclareLaunchArgument('teleop', default_value='false', choices=['true', 'false'],
                              description='true: no Nav2, so you can map with teleop without Nav2 fighting it over /cmd_vel. '
                                          'Ctrl+C saves the map; launch again without teleop (mode:=localisation) to navigate'),
        # social and use_depth_camera START things on this Jetson (YOLO + the people tracker, the camera driver). On the
        # robot those run on Jetson 2 (jetson2_perception.launch.py people:=true), so both are off here. The people are
        # still drawn and avoided: people_node and the social layer always read /social_perception/tracks, from wherever
        DeclareLaunchArgument('social', default_value='false', choices=['true', 'false'],
                              description='true: run the YOLO server and the people tracker on this Jetson'),
        DeclareLaunchArgument('use_lidar', default_value='true', choices=['true', 'false'],
                              description='use lidar scans for SLAM and costmap obstacles'),
        DeclareLaunchArgument('use_depth_camera', default_value='false', choices=['true', 'false'],
                              description='true: the camera is on this Jetson: start its driver and use RGB-D in SLAM'),
        DeclareLaunchArgument('camera_obstacles', default_value=use_depth_camera, choices=['true', 'false'],
                              description='true: low obstacles from the camera in the costmaps, from its depth image '
                                          '(works with the camera on the other Jetson too)'),
        DeclareLaunchArgument('local_obstacles', default_value='true', choices=['true', 'false'],
                              description='false: no lidar or camera obstacles in either costmap, only the map and the '
                                          'people (social layer). SLAM still uses the sensors. The robot then only avoids '
                                          'the map and people: it will drive into anything that is not on the map'),
        # 65, not the map's 45: the handle and hand marks measured on 2026-12-05 sat up to ~60 deg off straight back
        DeclareLaunchArgument('nav_rear_filter_deg', default_value='65.0',
                              description='the local costmap ignores lidar returns in this wedge either side of straight '
                                          'back (the handle and the person holding it). 0 = off'),
        DeclareLaunchArgument('start_femto', default_value=OrSubstitution(use_depth_camera, LaunchConfiguration('social')),
                              choices=['true', 'false'], description='start Femto driver for depth or social navigation'),
        OpaqueFunction(function=require_navigation_sensor, condition=UnlessCondition(OrSubstitution(use_lidar, use_depth_camera))),

        # share one camera between rgb-d slam, nav2 and social perception
        ExecuteProcess(
            # no point cloud from the driver: nobody else uses it, and we make a lighter one below
            cmd=['ros2', 'launch', os.path.join(SRC_DIR, 'hardware', 'camera', 'launch', 'camera.launch.py'),
                 'enable_point_cloud:=false'],
            output='screen', condition=IfCondition(LaunchConfiguration('start_femto')),
        ),
        # the local costmap's camera cloud, made here from the depth image, wherever the camera is (this Jetson or the
        # other one, over the Ethernet cable). The driver's own cloud was ~229 000 points a frame and cost a lot to make,
        # send and trace; every 4th pixel, merged into 5 cm cubes, is a few thousand points with the same 5 cm detail
        Node(
            package='rtabmap_util', executable='point_cloud_xyz', name='camera_cloud', output='screen',
            parameters=[{'decimation': 4, 'voxel_size': 0.05, 'min_depth': 0.2, 'max_depth': 3.0,
                         'approx_sync': True, 'qos': 2, 'qos_camera_info': 2}],  # 2 = best effort, like the camera
            remappings=[('depth/image', '/camera/depth/image_raw'), ('depth/camera_info', '/camera/depth/camera_info'),
                        ('cloud', '/navigation/camera_points')],
            condition=IfCondition(AndSubstitution(camera_obstacles, LaunchConfiguration('local_obstacles'))),
        ),

        # the base, with the motors turned on once it's connected
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(SRC_DIR, 'bringup', 'launch', 'base.launch.py')),
            launch_arguments={'port': LaunchConfiguration('pioneer_port'),
                              'enable_motors': LaunchConfiguration('enable_motors'),
                              'base_cmd_vel_topic': LaunchConfiguration('base_cmd_vel_topic')}.items(),
        ),
        # lidar, robot model and RTAB-Map. start_base:=false because the base is started above.
        # odom_frame_id:=odom: RTAB-Map reads the wheel odometry from TF instead of matching /odom messages to scans.
        # mode goes through to slam.launch.py
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(SRC_DIR, 'autonomy', 'slam', 'launch', 'mapping.launch.py')),
            launch_arguments={
                'start_base': 'false',
                'database_path': LaunchConfiguration('database_path'),
                'mode': LaunchConfiguration('mode'),
                'odom_frame_id': 'odom',
                'start_camera': 'false',
                'use_rgbd': use_depth_camera,
                'subscribe_scan_cloud': use_lidar,
                'lidar_port': LaunchConfiguration('lidar_port'),
                'filter': LaunchConfiguration('filter'),
                'rviz': LaunchConfiguration('rviz'),
            }.items(),
        ),
        # the local costmap's lidar cloud: the deskewed cloud without the wedge behind the robot, where the lidar sees
        # the handle and the hand holding it in every scan. Marked there, they sat just behind the footprint, and every
        # turn swung the back corners through them: RPP "collision ahead" before every move. The same filter as the
        # map's (slam/rear_cloud_filter.py, filter:=rear), a separate copy so the costmap gets it whatever the mapping
        # filter is. Both costmaps read it. Off with local_obstacles:=false (the costmaps then read no sensor) or use_lidar:=false
        ExecuteProcess(
            cmd=['python3', os.path.join(SRC_DIR, 'autonomy', 'slam', 'rear_cloud_filter.py'), '--ros-args',
                 '-r', '__node:=rear_cloud_filter_nav',
                 '-r', '/unilidar/cloud:=/unilidar/cloud/deskewed',
                 '-r', '/unilidar/cloud_rear_filtered:=/unilidar/cloud_nav',
                 '-p', ['rear_half_angle_deg:=', LaunchConfiguration('nav_rear_filter_deg')]],
            condition=IfCondition(AndSubstitution(use_lidar, LaunchConfiguration('local_obstacles'))),
            output='screen',
        ),
        # Nav2 with the real-robot params. Not with teleop:=true, so the keyboard has /cmd_vel to itself.
        # bond_timeout 0 = no heartbeat check. With it, Nav2's lifecycle manager switches ALL of Nav2 off as soon as one
        # server misses its heartbeat (4 s by default; 10 s wasn't enough either), and then every goal is rejected
        # ("Action server is inactive"). On the Jetson that kept happening at startup, while RTAB-Map loads the map.
        # Without the check, a really crashed controller isn't noticed by Nav2, but the robot still stops: the base
        # driver zeroes the speed when no cmd_vel arrives for 0.2 s. navigation_launch.py doesn't pass the params file
        # to the lifecycle manager, so it's set here, only for the nodes in this group
        GroupAction(
            condition=UnlessCondition(LaunchConfiguration('teleop')),
            scoped=True,
            actions=[
                SetParameter(name='bond_timeout', value=0.0),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])),
                    launch_arguments={'params_file': IfElseSubstitution(camera_obstacles, if_value=depth_nav2_params, else_value=nav2_params),
                                      'use_sim_time': 'false', 'use_composition': 'False',
                                      # switched on by nav2_starter.py once the base and RTAB-Map are there: by itself
                                      # Nav2 gives up after a minute, for good, when the base is switched on later
                                      'autostart': 'false'}.items(),
                ),
                ExecuteProcess(cmd=['python3', os.path.join(SRC_DIR, 'autonomy', 'navigation', 'navigation_nodes', 'nav2_starter.py')],
                               output='screen'),
            ],
        ),
        # and our nodes
        OpaqueFunction(function=launch_navigation_nodes),
        # with social:=true, the people for the social layer
        *social_nav(),
    ])
