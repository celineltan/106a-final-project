import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, filename, **arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', filename)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=arguments.items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        include('realsense2_camera', 'rs_launch.py'),
        include('ros2_aruco', 'aruco_recognition.launch.py'),
        include('ur_moveit_config', 'ur_moveit.launch.py',
                ur_type='ur7e', launch_rviz=LaunchConfiguration('launch_rviz')),
        Node(package='planning', executable='tf', output='screen'),
        Node(package='planning', executable='planning_scene_obstacles', output='screen'),
        Node(package='planning', executable='localizer', output='screen'),
    ])
