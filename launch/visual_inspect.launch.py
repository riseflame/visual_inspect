"""Launch visual inspection: MoveIt2 demo backend + custom RViz2 + dashboard."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    vi_share = get_package_share_directory('visual_inspect')
    moveit_share = get_package_share_directory('dofbot_pro_moveit')

    params = os.path.join(vi_share, 'config', 'params.yaml')
    rviz_config = os.path.join(vi_share, 'config', 'minimal.rviz')

    moveit_config = (
        MoveItConfigsBuilder('DOFBOT_Pro-V24', package_name='dofbot_pro_moveit')
        .to_moveit_configs()
    )

    # MoveIt demo: rsp + ros2_control (mock) + spawners + move_group + rviz
    # We disable its built-in rviz and use our own custom config
    moveit_demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_share, 'launch', 'demo.launch.py')),
        launch_arguments={'use_rviz': 'false'}.items(),
    )

    # Custom RViz2 with our minimal config
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
        output='log',
    )

    model_visualizer = Node(
        package='visual_inspect',
        executable='model_visualizer',
        name='model_visualizer',
        parameters=[params],
        output='screen',
    )

    planner = Node(
        package='visual_inspect',
        executable='inspection_planner',
        name='inspection_planner',
        parameters=[params],
        output='screen',
    )

    dashboard = Node(
        package='visual_inspect',
        executable='inspection_dashboard',
        name='inspection_dashboard',
        output='screen',
    )

    return LaunchDescription([
        moveit_demo,
        rviz2,
        model_visualizer,
        planner,
        dashboard,
    ])
