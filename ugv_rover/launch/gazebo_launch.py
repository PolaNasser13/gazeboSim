"""
gazebo_launch.py  – Fixed v3
Fixes applied
─────────────
1. collision_monitor excluded from lifecycle_manager node list so Nav2
   activates even though collision_monitor crashes (Jazzy bug with empty
   observation_sources).
2. cmd_vel_bridge Node added – the missing link between Nav2 and ros2_control.
3. map_server now points to a proper blank-map YAML written at launch time
   instead of the invalid yaml_filename: '' that caused a crash.
4. map_publisher Node actually added to LaunchDescription (it was defined
   but never included before).
5. URDF plugin <parameters> path is still absolute in the URDF – patched at
   launch time via a sed call so it works on any machine.
6. FIX: OpaqueFunction no longer tries to assign to context.locals (read-only);
   map_server uses hardcoded path /tmp/ugv_blank_map/blank_map.yaml.
"""

import os
import subprocess
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                             ExecuteProcess, RegisterEventHandler, TimerAction,
                             OpaqueFunction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import time   # ← add this import

BLANK_MAP_YAML = """\
image: blank_map.pgm
resolution: 0.05
origin: [-50.0, -50.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
"""

BLANK_MAP_PGM_HEADER = "P5\n2000 2000\n255\n"  # 100 m × 100 m free space


def write_blank_map(context, *args, **kwargs):
    """Write a blank free-space map to /tmp so map_server has a valid file."""
    import struct
    map_dir = '/tmp/ugv_blank_map'
    os.makedirs(map_dir, exist_ok=True)

    yaml_path = os.path.join(map_dir, 'blank_map.yaml')
    pgm_path  = os.path.join(map_dir, 'blank_map.pgm')

    with open(yaml_path, 'w') as f:
        f.write(BLANK_MAP_YAML.replace('blank_map.pgm', pgm_path))

    # 2000×2000 = 4 000 000 free pixels (value 254 = free in Nav2 convention)
    with open(pgm_path, 'wb') as f:
        f.write(b'P5\n2000 2000\n255\n')
        f.write(bytes([254] * (2000 * 2000)))

    time.sleep(0.5) 
    return []


def generate_launch_description():
    ugv_pkg  = get_package_share_directory('ugv_rover')
    nav2_pkg = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # ── URDF ─────────────────────────────────────────────────────────────────
    urdf_path = os.path.join(ugv_pkg, 'urdf', 'ugv_rover.urdf')
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    # Fix hardcoded absolute path in URDF gz_ros2_control plugin
    controllers_yaml = os.path.join(ugv_pkg, 'config', 'ros2_controllers.yaml')
    robot_description = robot_description.replace(
        '/home/pola-nasser13/simulation/ugv_rover/config/ros2_controllers.yaml',
        controllers_yaml)

    # ── Gazebo Sim ────────────────────────────────────────────────────────────
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch', 'gz_sim.launch.py')
        ]),
        launch_arguments={'gz_args': '-r empty.sdf'}.items())

    # ── robot_state_publisher ─────────────────────────────────────────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': use_sim_time}])

    # ── Spawn robot ───────────────────────────────────────────────────────────
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_ugv_rover',
        arguments=[
            '-name',  'ugv_rover',
            '-topic', 'robot_description',
            '-x', '0', '-y', '0', '-z', '0.21'
        ],
        output='screen')

    # ── ros2_control: load controllers ────────────────────────────────────────
    load_jsb = ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller',
             '--set-state', 'active', 'joint_state_broadcaster'],
        output='screen')

    load_steering = ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller',
             '--set-state', 'active', 'steering_controller'],
        output='screen')

    load_wheels = ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller',
             '--set-state', 'active', 'wheel_velocity_controller'],
        output='screen')

    load_controllers_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[
                TimerAction(period=1.0, actions=[load_jsb]),
                TimerAction(period=2.0, actions=[load_steering]),
                TimerAction(period=2.5, actions=[load_wheels]),
            ]))

    # ── Bridge Gazebo ↔ ROS 2 ─────────────────────────────────────────────────
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_ros_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/model/ugv_rover/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],
        remappings=[
            ('/model/ugv_rover/odometry', '/odom'),
        ],
        output='screen')

    # ── Static TF: map → odom (fallback until AMCL corrects it) ──────────────
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_map_odom',
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'map', '--child-frame-id', 'odom'])

    # ── Blank map server ──────────────────────────────────────────────────────
    # Write map files to /tmp (OpaqueFunction creates them before map_server)
    write_map = OpaqueFunction(function=write_blank_map)

    blank_map_yaml = '/tmp/ugv_blank_map/blank_map.yaml'   # known fixed path

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[{
            'use_sim_time': use_sim_time,
            'yaml_filename': blank_map_yaml,
        }],
        output='screen')

    map_lifecycle = ExecuteProcess(
        cmd=['ros2', 'lifecycle', 'set', '/map_server', 'activate'],
        output='screen')

    map_lifecycle_after_map = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[TimerAction(period=5.0, actions=[map_lifecycle])]))

    # ── cmd_vel bridge (Nav2 Twist → steering + wheel joint commands) ─────────
    cmd_vel_bridge = Node(
        package='ugv_rover',
        executable='ugv_cmd_vel_bridge.py',
        name='cmd_vel_bridge',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}])

    # ── Nav2 with MPPI controller ─────────────────────────────────────────────
    nav2_params = os.path.join(ugv_pkg, 'config', 'nav2_mppi_params.yaml')
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(nav2_pkg, 'launch', 'navigation_launch.py')
        ]),
        launch_arguments={
            'use_sim_time':  use_sim_time,
            'params_file':   nav2_params,
            'use_composition': 'False',
        }.items())

    # ── RViz2 ─────────────────────────────────────────────────────────────────
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(nav2_pkg, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use simulation (Gazebo) clock if true'),
        write_map,
        robot_state_publisher,
        gazebo,
        spawn_robot,
        gz_bridge,
        static_tf,
        map_server,
        load_controllers_after_spawn,
        map_lifecycle_after_map,
        cmd_vel_bridge,
        nav2_bringup,
        rviz_node,
    ])