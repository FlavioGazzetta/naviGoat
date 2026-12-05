from pathlib import Path
from uuid import uuid4

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include_package_launch(package, filename, launch_arguments=None):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=launch_arguments)


def create_default_map_directory(context, default_database_path):
    if LaunchConfiguration('database_path').perform(context) == str(default_database_path):
        default_database_path.parent.mkdir(parents=True, exist_ok=True)


def generate_launch_description():
    default_database_path = Path('/workspace/map') / f'navigoat-{uuid4().hex}.db'
    return LaunchDescription([
        DeclareLaunchArgument('database_path', default_value=str(default_database_path),
                              description='RTAB-Map database path, defaults to a new file in /workspace/map'),
        DeclareLaunchArgument('use_depth_camera', default_value='true', choices=['true', 'false'],
                              description='use Femto RGB-D input for SLAM and local costmap obstacles'),
        DeclareLaunchArgument('filter', default_value='rear', choices=['rear', 'object', 'deskew', 'none']),
        OpaqueFunction(function=create_default_map_directory, args=[default_database_path]),
        # navigation already starts bringup's base driver
        include_package_launch('navigation_nodes', 'navigation_robot.launch.py', launch_arguments={
            'database_path': LaunchConfiguration('database_path'),
            'use_depth_camera': LaunchConfiguration('use_depth_camera'),
            'filter': LaunchConfiguration('filter'),
        }.items()),
        include_package_launch('handle_nodes', 'handle_launch.py'),
        include_package_launch('wristband_nodes', 'wristband_launch.py'),
    ])
