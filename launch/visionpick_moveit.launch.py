"""Use the installed UR model and controllers with VisionPick's OMPL pipeline."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, IfElseSubstitution
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    package = 'ur_moveit_config'
    # The simulation names the robot "ur" for every variant, including ur5e.
    model = (MoveItConfigsBuilder(robot_name='ur', package_name=package)
             .robot_description_semantic(Path('srdf/ur.srdf.xacro'), {'name': 'ur'})
             .planning_pipelines(pipelines=['ompl'], load_all=False)
             .to_moveit_configs())
    shared = dict(use_sim_time=True, warehouse_plugin='warehouse_ros_sqlite::DatabaseConnection',
                  warehouse_host=str(Path.home()/'.ros/warehouse_ros.sqlite'))
    wait = Node(package='ur_robot_driver', executable='wait_for_robot_description')
    # Keep controller callbacks mapped until the ROS executor is destroyed.
    # Limit this workaround to move_group in this launch.
    lib = Path(get_package_prefix('moveit_simple_controller_manager'))/'lib/libmoveit_simple_controller_manager.so'
    retain = {'LD_PRELOAD': f"{lib.resolve(strict=True)} {os.getenv('LD_PRELOAD', '')}".strip()}
    # RGB supplies explicit collision boxes, never OctoMap depth updates.
    scene = {'publish_robot_description_semantic': True, 'sensors': ['overhead_rgb'],
             'overhead_rgb.sensor_plugin': '~'}
    planner = Node(package='moveit_ros_move_group', executable='move_group', output='screen', additional_env=retain,
                   parameters=[model.to_dict(), shared, scene])
    view = IfElseSubstitution(LaunchConfiguration('interactive'),
                              if_value=str(Path(get_package_share_directory(package))/'config/moveit.rviz'),
                              else_value=str(Path(__file__).resolve().parents[1]/'config/monitor.rviz'))
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2_moveit',
                condition=IfCondition(LaunchConfiguration('launch_rviz')),
                arguments=['-d', view],
                parameters=[model.robot_description, model.robot_description_semantic,
                            model.robot_description_kinematics, model.planning_pipelines,
                            model.joint_limits, shared])
    return LaunchDescription([
        DeclareLaunchArgument('interactive', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=[planner, rviz])), wait])
