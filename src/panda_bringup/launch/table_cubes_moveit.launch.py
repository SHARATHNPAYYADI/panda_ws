"""The table and cubes scene in Gazebo, with MoveIt, RViz, the cube detector and the web page."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

# Must match the table top height in worlds/table_cubes.world
TABLE_HEIGHT = 0.75


def generate_launch_description():
    pkg_share = get_package_share_directory('panda_bringup')
    urdf_path = os.path.join(pkg_share, 'description', 'models', 'panda', 'panda.urdf.xacro')
    rviz_config = os.path.join(
        get_package_share_directory('panda_moveit_config'), 'config', 'moveit.rviz')

    # Same robot description as the one spawned in Gazebo
    moveit_config = (
        MoveItConfigsBuilder('panda', package_name='panda_moveit_config')
        .robot_description(file_path=urdf_path, mappings={'base_z': str(TABLE_HEIGHT)})
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs())

    scene = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'table_cubes.launch.py')))

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        parameters=[moveit_config.to_dict(), {'use_sim_time': True}],
        output='screen')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {'use_sim_time': True},
        ],
        output='log')

    cube_detector = Node(
        package='panda_object_detection',
        executable='cube_detector',
        parameters=[{'use_sim_time': True}],
        output='screen')

    # Talk to the robot at http://localhost:8080. Turn off with web:=false
    web = Node(
        package='panda_bringup',
        executable='robot_web',
        condition=IfCondition(LaunchConfiguration('web')),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('web', default_value='true',
                              description='Start the web page for talking to the robot'),
        scene, move_group, rviz, cube_detector, web])
