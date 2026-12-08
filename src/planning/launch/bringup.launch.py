import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def include(package, filename, **arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', filename)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=arguments.items())


def generate_launch_description():
    detector = LaunchConfiguration('detector')
    color = IfCondition(PythonExpression(["'", detector, "' == 'color'"]))
    tag = IfCondition(PythonExpression(["'", detector, "' == 'tag'"]))
    cup_tags = IfCondition(PythonExpression(["'", detector, "' == 'aruco'"]))
    return LaunchDescription([
        DeclareLaunchArgument('detector', default_value='color', choices=['color', 'aruco', 'tag']),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('tag_size', default_value='0.04'),  # black square, meters
        include('realsense2_camera', 'rs_launch.py', **{
            'pointcloud.enable': 'true',
            'rgb_camera.color_profile': '1920x1080x30',
        }),
        include('ur_moveit_config', 'ur_moveit.launch.py',
                ur_type='ur7e', launch_rviz=LaunchConfiguration('launch_rviz')),
        Node(package='planning', executable='tf', output='screen'),
        Node(package='planning', executable='planning_scene_obstacles', output='screen'),
        Node(package='planning', executable='color_detector', output='screen', condition=color),
        Node(package='planning', executable='aruco_detector', output='screen',
             parameters=[{'tag_size': ParameterValue(LaunchConfiguration('tag_size'), value_type=float)}],
             condition=cup_tags),
        # color mode: button 4 is marked by tag 23 (a 4x4 tag) instead of a color
        Node(package='planning', executable='aruco_detector', output='screen',
             parameters=[{'tag_size': ParameterValue(LaunchConfiguration('tag_size'), value_type=float),
                          'only_extra': True, 'dictionary': 'DICT_4X4_50'}],
             condition=color),
        Node(package='planning', executable='localizer', output='screen', condition=tag),
        # separate include so it only starts in tag mode
        GroupAction([include('ros2_aruco', 'aruco_recognition.launch.py')], condition=tag),
    ])
