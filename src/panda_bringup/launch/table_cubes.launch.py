"""Panda mounted on a table with a red cube and a blue cube, viewed in Gazebo."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Must match the table top height in worlds/table_cubes.world
TABLE_HEIGHT = 0.75


def generate_launch_description():
    pkg_share = get_package_share_directory('panda_bringup')
    urdf_path = os.path.join(pkg_share, 'description', 'models', 'panda', 'panda.urdf.xacro')
    world_path = os.path.join(pkg_share, 'worlds', 'table_cubes.world')

    robot_description = ParameterValue(
        Command(['xacro ', urdf_path, f' base_z:={TABLE_HEIGHT}']), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': world_path, 'gui': LaunchConfiguration('gui')}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    # The base height comes from the URDF, so the model is spawned at the origin
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'panda', '-timeout', '120'],
        output='screen')

    # Controllers hold the arm still and publish its joint states
    spawn_controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', 'panda_arm_controller',
                   'panda_gripper_controller_right', 'panda_gripper_controller_left'],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo window'),
        # Without this the Gazebo window crashes on startup (assertion on rendering::Camera)
        # unless /usr/share/gazebo/setup.sh was sourced in the shell
        AppendEnvironmentVariable('GAZEBO_RESOURCE_PATH', '/usr/share/gazebo-11'),
        gazebo,
        robot_state_publisher,
        spawn_robot,
        RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=[spawn_controllers])),
    ])
