"""Start arm_executor on its own, with MoveIt (the arm and gripper drivers must be up).

    ros2 launch execution arm_executor.launch.py
    ros2 launch execution arm_executor.launch.py gripper_open_at_start:=false launch_rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gripper_arg = DeclareLaunchArgument(
        'gripper_open_at_start', default_value='true',
        description='Whether the gripper is open when arm_executor starts')
    tolerance_arg = DeclareLaunchArgument(
        'arrive_tolerance', default_value='0.01',
        description='A goto_pose goal succeeds once the wrist is this close, in meters')
    rviz_arg = DeclareLaunchArgument('launch_rviz', default_value='true')

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ur_moveit_config'), 'launch', 'ur_moveit.launch.py')
        ),
        launch_arguments={
            'ur_type': 'ur7e',
            'launch_rviz': LaunchConfiguration('launch_rviz'),
        }.items(),
    )

    arm_executor = Node(
        package='execution',
        executable='arm_executor',
        name='arm_executor',
        output='screen',
        parameters=[{
            'gripper_open_at_start': ParameterValue(
                LaunchConfiguration('gripper_open_at_start'), value_type=bool),
            'arrive_tolerance': ParameterValue(
                LaunchConfiguration('arrive_tolerance'), value_type=float),
        }],
    )

    return LaunchDescription([gripper_arg, tolerance_arg, rviz_arg, moveit_launch, arm_executor])
