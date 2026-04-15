
import os
import launch
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.actions import EmitEvent
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():
    pkg_dir      = get_package_share_directory('my_package')
    ugv_pkg_dir  = get_package_share_directory('ugv_rover')

    # ── URDF ─────────────────────────────────────────────────────────────────
    robot_urdf_path = os.path.join(ugv_pkg_dir, 'urdf', 'ugv_rover.urdf')

    robot_description = ParameterValue(
        Command(['cat ', robot_urdf_path]),
        value_type=str
    )

    # ── Webots simulator ──────────────────────────────────────────────────────
    webots = WebotsLauncher(
        world=os.path.join(pkg_dir, 'worlds', 'my_world.wbt')
    )

    # ── Webots ↔ ROS 2 controller bridge ─────────────────────────────────────
    my_robot_driver = WebotsController(
        robot_name='rover',
        parameters=[
            {'robot_description': robot_urdf_path},
        ]
    )

    # ── robot_state_publisher (publishes /tf for all URDF joints) ─────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}]
    )

    # ── Static TF: map → odom (identity; Nav2 expects this) ───────────────────
    static_tf_map_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_map_odom',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']
    )

    # ── Mini-mapper (LiDAR + depth camera → OccupancyGrid) ───────────────────
    mini_mapper = Node(
        package='my_package',
        executable='mini_mapper',
        parameters=[
            {'camera_topic': '/camera/depth/points'}   # adjust to actual topic
        ]
    )

    # ── Nav2 local costmap (requires config/nav2_costmap.yaml) ────────────────
    nav2_costmap_config = os.path.join(pkg_dir, 'config', 'nav2_costmap.yaml')
    local_costmap = Node(
        package='nav2_costmap_2d',
        executable='nav2_costmap_2d',
        name='local_costmap',
        parameters=[nav2_costmap_config,
                    {'use_sim_time': True}],
        output='screen'
    )

    # ── Shutdown when Webots exits ─────────────────────────────────────────────
    webots_exit_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=webots,
            on_exit=[EmitEvent(event=Shutdown())]
        )
    )

    return LaunchDescription([
        webots,
        my_robot_driver,
        robot_state_publisher,
        static_tf_map_odom,
        mini_mapper,
        local_costmap,
        webots_exit_handler,
    ])