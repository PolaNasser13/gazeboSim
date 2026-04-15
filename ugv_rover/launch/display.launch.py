
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ugv_rover')

    # ── FIX: correct URDF filename ────────────────────────────────────────────
    urdf_file = os.path.join(pkg, 'urdf', 'ugv_rover.urdf')
    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    rviz_config = os.path.join(pkg, 'config', 'display.rviz')
    rviz_args = ['-d', rviz_config] if os.path.isfile(rviz_config) else []

    return LaunchDescription([
        # Publishes /robot_description and /tf joint transforms
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description,
                         'use_sim_time': False}],
            output='screen',
        ),
        # Interactive joint slider GUI
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            output='screen',
        ),
        # RViz2 visualiser
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=rviz_args,
            output='screen',
        ),
    ])